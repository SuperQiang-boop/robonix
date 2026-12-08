// SPDX-License-Identifier: MulanPSL-2.0
//! Exclusive-resource arbitration: calls sharing a declared resource key run
//! one at a time, in arrival order, across all plans and sessions.

use crate::config::ResourcesConfig;
use std::collections::{HashMap, VecDeque};
use std::sync::Arc;
use std::time::Duration;
use tokio::sync::{Mutex, Notify};

/// Shared arbitration state for one Executor process.
#[derive(Clone, Default)]
pub struct ResourceArbiter {
    /// Provider-to-keys declarations and the optional queue timeout.
    config: Arc<ResourcesConfig>,
    /// Per-key holder and FIFO of waiters, guarded by one lock so multi-key
    /// acquisition is atomic.
    inner: Arc<Mutex<HashMap<String, KeyState>>>,
    /// Wakes every waiter whenever any key is released.
    released: Arc<Notify>,
}

/// One resource key's current holder and the calls queued for it.
#[derive(Default)]
struct KeyState {
    /// Ticket and plan of the call currently occupying the key, if any.
    holder: Option<(u64, String)>,
    /// Tickets waiting for the key, in arrival order.
    queue: VecDeque<u64>,
}

/// Identifies one call's claim so release matches exactly what was acquired.
#[derive(Clone)]
pub struct ResourceClaim {
    /// Keys this call occupies; empty when its provider declares no resources.
    keys: Vec<String>,
    /// Process-unique ticket distinguishing this claim from every other.
    ticket: u64,
    /// Arbiter the claim releases back to.
    arbiter: ResourceArbiter,
}

/// Why a call could not acquire its resources.
#[derive(Debug)]
pub enum AcquireError {
    /// The plan was cancelled while the call was queued.
    Cancelled,
    /// The configured queue timeout elapsed; carries the blocking holder's plan.
    Timeout(String),
}

impl ResourceArbiter {
    /// Build an arbiter from validated deployment declarations.
    pub fn new(config: ResourcesConfig) -> Self {
        Self {
            config: Arc::new(config),
            inner: Arc::new(Mutex::new(HashMap::new())),
            released: Arc::new(Notify::new()),
        }
    }

    /// The keys a call to this provider occupies, in declaration order.
    pub fn keys_for(&self, provider_id: &str) -> Vec<String> {
        self.config
            .rules
            .iter()
            .find(|rule| rule.target_provider_id == provider_id)
            .map(|rule| rule.keys.clone())
            .unwrap_or_default()
    }

    /// Wait until every key is free, then occupy them all atomically.
    /// `is_cancelled` is polled while queued so a cancelled plan leaves the
    /// queue without dispatching. Returns the claim that releases the keys.
    pub async fn acquire(
        &self,
        keys: Vec<String>,
        ticket: u64,
        plan_id: &str,
        mut is_cancelled: impl FnMut() -> std::pin::Pin<Box<dyn Future<Output = bool> + Send>> + Send,
    ) -> Result<ResourceClaim, AcquireError> {
        let claim = ResourceClaim {
            keys: keys.clone(),
            ticket,
            arbiter: self.clone(),
        };
        if keys.is_empty() {
            return Ok(claim);
        }
        let deadline = self
            .config
            .queue_timeout_ms
            .filter(|ms| *ms > 0)
            .map(|ms| tokio::time::Instant::now() + Duration::from_millis(ms));
        loop {
            // Register before checking so a release between check and wait
            // cannot be missed.
            let notified = self.released.notified();
            let mut notified = std::pin::pin!(notified);
            notified.as_mut().enable();
            let blocker = {
                let mut table = self.inner.lock().await;
                if keys
                    .iter()
                    .all(|key| table.get(key).is_none_or(|state| state.holder.is_none()))
                {
                    for key in &keys {
                        table.entry(key.clone()).or_default().holder =
                            Some((ticket, plan_id.to_string()));
                    }
                    return Ok(claim);
                }
                // Enqueue on every occupied key so FIFO order holds and the
                // holder can be named in a timeout.
                let mut blocker = None;
                for key in &keys {
                    let state = table.entry(key.clone()).or_default();
                    if let Some((_, holder_plan)) = &state.holder {
                        if blocker.is_none() {
                            blocker = Some(holder_plan.clone());
                        }
                        if !state.queue.contains(&ticket) {
                            state.queue.push_back(ticket);
                        }
                    }
                }
                blocker
            };
            if is_cancelled().await {
                self.dequeue(&keys, ticket).await;
                return Err(AcquireError::Cancelled);
            }
            let expired = match deadline {
                Some(deadline) => tokio::time::timeout_at(deadline, notified).await.is_err(),
                None => {
                    notified.await;
                    false
                }
            };
            if expired {
                self.dequeue(&keys, ticket).await;
                return Err(AcquireError::Timeout(blocker.unwrap_or_default()));
            }
        }
    }

    /// The plan holding any of these keys, for reporting why a call waits.
    pub async fn blocking_plan(&self, keys: &[String]) -> Option<String> {
        let table = self.inner.lock().await;
        keys.iter().find_map(|key| {
            table
                .get(key)
                .and_then(|state| state.holder.as_ref())
                .map(|(_, plan)| plan.clone())
        })
    }

    /// Remove a ticket from every key's queue without touching holders.
    async fn dequeue(&self, keys: &[String], ticket: u64) {
        let mut table = self.inner.lock().await;
        for key in keys {
            if let Some(state) = table.get_mut(key) {
                state.queue.retain(|queued| *queued != ticket);
            }
        }
    }

    /// Release a claim's keys and wake the next waiters.
    async fn release(&self, keys: &[String], ticket: u64) {
        {
            let mut table = self.inner.lock().await;
            for key in keys {
                if let Some(state) = table.get_mut(key) {
                    if state
                        .holder
                        .as_ref()
                        .is_some_and(|(held, _)| *held == ticket)
                    {
                        state.holder = None;
                    }
                    state.queue.retain(|queued| *queued != ticket);
                }
            }
        }
        self.released.notify_waiters();
    }
}

impl ResourceClaim {
    /// Give the occupied keys back once the call and its verification finish.
    pub async fn release(self) {
        if !self.keys.is_empty() {
            self.arbiter.release(&self.keys, self.ticket).await;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::ResourceRule;

    fn arbiter(timeout_ms: Option<u64>) -> ResourceArbiter {
        ResourceArbiter::new(ResourcesConfig {
            rules: vec![ResourceRule {
                target_provider_id: "nav".into(),
                keys: vec!["base".into()],
            }],
            queue_timeout_ms: timeout_ms,
        })
    }

    #[tokio::test]
    async fn shared_key_serializes_and_release_admits_the_next() {
        let arbiter = arbiter(None);
        let first = arbiter
            .acquire(vec!["base".into()], 1, "p1", || Box::pin(async { false }))
            .await
            .unwrap();
        let second_task = {
            let arbiter = arbiter.clone();
            tokio::spawn(async move {
                arbiter
                    .acquire(vec!["base".into()], 2, "p2", || Box::pin(async { false }))
                    .await
                    .unwrap()
            })
        };
        // The second claim must wait while the first holds the key.
        tokio::time::sleep(Duration::from_millis(20)).await;
        assert!(!second_task.is_finished());
        first.release().await;
        let second = tokio::time::timeout(Duration::from_secs(1), second_task)
            .await
            .unwrap()
            .unwrap();
        second.release().await;
        // Unrelated keys never wait.
        arbiter
            .acquire(vec!["arm".into()], 3, "p3", || Box::pin(async { false }))
            .await
            .unwrap()
            .release()
            .await;
    }

    #[tokio::test]
    async fn cancellation_dequeues_and_timeout_names_the_holder() {
        let arbiter = arbiter(Some(30));
        let holder = arbiter
            .acquire(vec!["base".into()], 1, "p1", || Box::pin(async { false }))
            .await
            .unwrap();
        let error = arbiter
            .acquire(vec!["base".into()], 2, "p2", || Box::pin(async { false }))
            .await;
        assert!(matches!(error, Err(AcquireError::Timeout(holder_id)) if holder_id == "p1"));
        let cancelled = arbiter
            .acquire(vec!["base".into()], 3, "p3", || Box::pin(async { true }))
            .await;
        assert!(matches!(cancelled, Err(AcquireError::Cancelled)));
        holder.release().await;
        // Both waiters left the queue; a fresh claim proceeds at once.
        arbiter
            .acquire(vec!["base".into()], 4, "p4", || Box::pin(async { false }))
            .await
            .unwrap()
            .release()
            .await;
    }

    #[tokio::test]
    async fn multi_key_acquisition_is_atomic() {
        let arbiter = ResourceArbiter::new(ResourcesConfig {
            rules: vec![],
            queue_timeout_ms: None,
        });
        let a = arbiter
            .acquire(vec!["x".into()], 1, "p1", || Box::pin(async { false }))
            .await
            .unwrap();
        // Claim 2 wants x and y; it must not take y while waiting for x,
        // or claim 3 (y only) would starve behind a blocked call.
        let task = {
            let arbiter = arbiter.clone();
            tokio::spawn(async move {
                arbiter
                    .acquire(vec!["x".into(), "y".into()], 2, "p2", || {
                        Box::pin(async { false })
                    })
                    .await
                    .unwrap()
            })
        };
        tokio::time::sleep(Duration::from_millis(20)).await;
        let c = arbiter
            .acquire(vec!["y".into()], 3, "p3", || Box::pin(async { false }))
            .await
            .unwrap();
        c.release().await;
        a.release().await;
        task.await.unwrap().release().await;
    }
}
