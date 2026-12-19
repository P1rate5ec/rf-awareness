//! Alert sinks (plan section 4.7). Text and JSON only: no sink keys a radio (R4); a
//! customer's PTT gateway or bridge receives the alert and transmits it under the
//! customer's own licence.
//!
//! Personal information (R5, `docs/privacy-defaults.md`): alert sinks **never** receive
//! `PersonalInfo`, whatever role a sink is configured with. Alert `text`/`title` never
//! contain operator ID or location, [`Alert`] serialises without them, and no sink adds an
//! `operator` object. A [`WebhookConfig`] with `include_personal_info = true` is refused at
//! construction; people who need exact operator data use the audited investigator API.
//! [`DeliveryReceipt::personal_info_exposed`] is therefore always `false` for these sinks.

use crate::Alert;
use async_trait::async_trait;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

/// Proof of delivery (or acceptance by the next hop).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct DeliveryReceipt {
    pub sink_id: String,
    pub alert_id: u64,
    /// HTTP status for HTTP-based sinks.
    pub status: Option<u16>,
    /// `true` if exact personal information was sent: the caller must write an audit row.
    pub personal_info_exposed: bool,
}

#[derive(Debug, thiserror::Error)]
pub enum SinkError {
    #[error("transport error: {0}")]
    Transport(String),
    #[error("remote returned HTTP {0}")]
    Status(u16),
    #[error("no sink with id {0}")]
    UnknownSink(String),
    #[error("not implemented: {0}")]
    NotImplemented(&'static str),
    #[error("invalid sink configuration: {0}")]
    Config(&'static str),
}

/// A destination for alerts.
#[async_trait]
pub trait AlertSink: Send + Sync {
    fn id(&self) -> &str;
    async fn send(&self, a: &Alert) -> Result<DeliveryReceipt, SinkError>;
}

/// Writes alerts to `tracing` (target `alerts`). Never includes personal information.
pub struct LogSink {
    id: String,
}

impl LogSink {
    pub fn new(id: impl Into<String>) -> Self {
        Self { id: id.into() }
    }
}

#[async_trait]
impl AlertSink for LogSink {
    fn id(&self) -> &str {
        &self.id
    }
    async fn send(&self, a: &Alert) -> Result<DeliveryReceipt, SinkError> {
        tracing::warn!(
            target: "alerts",
            alert_id = a.id,
            rule = %a.rule_id,
            severity = a.severity.label(),
            "{}",
            a.text
        );
        Ok(DeliveryReceipt {
            sink_id: self.id.clone(),
            alert_id: a.id,
            status: None,
            personal_info_exposed: false,
        })
    }
}

fn default_timeout_ms() -> u64 {
    5000
}

/// Webhook sink configuration (e.g. from the server's TOML).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WebhookConfig {
    pub id: String,
    pub url: String,
    /// Must be `false` (the default). Alert sinks never receive personal information
    /// (`docs/privacy-defaults.md`); `true` makes [`WebhookSink::new`] fail so that an old
    /// config asking for it is not silently half-honoured.
    #[serde(default)]
    pub include_personal_info: bool,
    #[serde(default = "default_timeout_ms")]
    pub timeout_ms: u64,
    /// Optional bearer token for the receiver. Never logged.
    #[serde(default)]
    pub bearer_token: Option<String>,
}

/// JSON body posted by [`WebhookSink`]. Has no operator / personal-information field.
#[derive(Clone, Debug, Serialize)]
pub struct WebhookPayload<'a> {
    pub schema: &'static str,
    #[serde(flatten)]
    pub alert: &'a Alert,
}

/// JSON `POST` to a URL: the generic way to reach a customer's PTT gateway, bridge or
/// chat-ops endpoint. Text only; it never keys a radio.
pub struct WebhookSink {
    cfg: WebhookConfig,
    client: reqwest::Client,
}

impl WebhookSink {
    /// Fails with [`SinkError::Config`] if `include_personal_info` is set.
    pub fn new(cfg: WebhookConfig) -> Result<Self, SinkError> {
        if cfg.include_personal_info {
            return Err(SinkError::Config(
                "include_personal_info is not supported: alert sinks never receive personal \
                 information (docs/privacy-defaults.md); use the audited investigator API",
            ));
        }
        let client = reqwest::Client::builder()
            .timeout(Duration::from_millis(cfg.timeout_ms))
            .build()
            .map_err(|e| SinkError::Transport(e.to_string()))?;
        Ok(Self { cfg, client })
    }

    /// Build the JSON body (exposed for tests and previews).
    pub fn payload<'a>(&self, a: &'a Alert) -> WebhookPayload<'a> {
        WebhookPayload {
            schema: "rfn.alert.v1",
            alert: a,
        }
    }
}

#[async_trait]
impl AlertSink for WebhookSink {
    fn id(&self) -> &str {
        &self.cfg.id
    }
    async fn send(&self, a: &Alert) -> Result<DeliveryReceipt, SinkError> {
        let body = self.payload(a);
        let mut req = self.client.post(&self.cfg.url).json(&body);
        if let Some(tok) = &self.cfg.bearer_token {
            req = req.bearer_auth(tok);
        }
        let resp = req
            .send()
            .await
            .map_err(|e| SinkError::Transport(e.without_url().to_string()))?;
        let status = resp.status().as_u16();
        if !resp.status().is_success() {
            return Err(SinkError::Status(status));
        }
        Ok(DeliveryReceipt {
            sink_id: self.cfg.id.clone(),
            alert_id: a.id,
            status: Some(status),
            personal_info_exposed: false,
        })
    }
}

/// SMS provider. TODO(phase1): Twilio (or Canadian provider) implementation; check
/// Canadian sender-ID rules.
#[async_trait]
pub trait SmsGateway: Send + Sync {
    async fn send_sms(&self, to: &str, body: &str) -> Result<(), SinkError>;
}

/// Email transport. TODO(phase1): SMTP via `lettre`.
#[async_trait]
pub trait EmailTransport: Send + Sync {
    async fn send_email(&self, to: &str, subject: &str, body: &str) -> Result<(), SinkError>;
}

/// Placeholder gateway/transport that always reports `NotImplemented`.
pub struct Unconfigured;

#[async_trait]
impl SmsGateway for Unconfigured {
    async fn send_sms(&self, _to: &str, _body: &str) -> Result<(), SinkError> {
        Err(SinkError::NotImplemented("SMS gateway"))
    }
}
#[async_trait]
impl EmailTransport for Unconfigured {
    async fn send_email(&self, _to: &str, _subject: &str, _body: &str) -> Result<(), SinkError> {
        Err(SinkError::NotImplemented("email transport"))
    }
}

/// Short text for SMS / PTT text: "[HIGH] title. text", at most `max` chars.
pub fn short_text(a: &Alert, max: usize) -> String {
    let s = format!("[{}] {}", a.severity.label(), a.text);
    if s.chars().count() <= max {
        s
    } else {
        s.chars().take(max.saturating_sub(1)).collect::<String>() + "…"
    }
}

/// SMS sink: alert text only (never personal information).
pub struct SmsSink<G> {
    id: String,
    recipients: Vec<String>,
    gateway: G,
}

impl<G: SmsGateway> SmsSink<G> {
    pub fn new(id: impl Into<String>, recipients: Vec<String>, gateway: G) -> Self {
        Self {
            id: id.into(),
            recipients,
            gateway,
        }
    }
}

#[async_trait]
impl<G: SmsGateway> AlertSink for SmsSink<G> {
    fn id(&self) -> &str {
        &self.id
    }
    async fn send(&self, a: &Alert) -> Result<DeliveryReceipt, SinkError> {
        let body = short_text(a, 160);
        for r in &self.recipients {
            self.gateway.send_sms(r, &body).await?;
        }
        Ok(DeliveryReceipt {
            sink_id: self.id.clone(),
            alert_id: a.id,
            status: None,
            personal_info_exposed: false,
        })
    }
}

/// Email sink: alert title + text only (never personal information).
pub struct EmailSink<T> {
    id: String,
    recipients: Vec<String>,
    transport: T,
}

impl<T: EmailTransport> EmailSink<T> {
    pub fn new(id: impl Into<String>, recipients: Vec<String>, transport: T) -> Self {
        Self {
            id: id.into(),
            recipients,
            transport,
        }
    }
}

#[async_trait]
impl<T: EmailTransport> AlertSink for EmailSink<T> {
    fn id(&self) -> &str {
        &self.id
    }
    async fn send(&self, a: &Alert) -> Result<DeliveryReceipt, SinkError> {
        let subject = format!("[{}] {}", a.severity.label(), a.title);
        for r in &self.recipients {
            self.transport.send_email(r, &subject, &a.text).await?;
        }
        Ok(DeliveryReceipt {
            sink_id: self.id.clone(),
            alert_id: a.id,
            status: None,
            personal_info_exposed: false,
        })
    }
}

/// Routes each alert to the sinks named in [`Alert::sinks`].
#[derive(Default, Clone)]
pub struct SinkRouter {
    sinks: HashMap<String, Arc<dyn AlertSink>>,
}

impl SinkRouter {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn add(&mut self, sink: Arc<dyn AlertSink>) {
        self.sinks.insert(sink.id().to_owned(), sink);
    }
    /// Deliver sequentially to each named sink; one result per name, in order.
    /// TODO(phase1): retries with backoff and a persistent outbox.
    pub async fn dispatch(&self, a: &Alert) -> Vec<(String, Result<DeliveryReceipt, SinkError>)> {
        let mut out = Vec::with_capacity(a.sinks.len());
        for name in &a.sinks {
            let r = match self.sinks.get(name) {
                Some(s) => s.send(a).await,
                None => Err(SinkError::UnknownSink(name.clone())),
            };
            out.push((name.clone(), r));
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{AlertKind, Severity};
    use rfn_types::{TimeQuality, Timestamp};

    #[test]
    fn short_text_truncates_on_char_boundary() {
        let a = Alert {
            id: 1,
            rule_id: "r".into(),
            kind: AlertKind::NodeOffline,
            severity: Severity::Low,
            ts: Timestamp {
                unix_ns: 0,
                quality: TimeQuality::Free,
            },
            subject: "s".into(),
            title: "t".into(),
            text: "é".repeat(300),
            sinks: vec![],
            track_id: None,
            node: None,
            location: None,
            location_uncertainty_m: None,
            operator: None,
        };
        let s = short_text(&a, 160);
        assert_eq!(s.chars().count(), 160);
        assert!(s.starts_with("[LOW] é") && s.ends_with('…'));
    }
}
