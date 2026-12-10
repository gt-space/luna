use std::{
    sync::{
        atomic::{AtomicU64, Ordering},
        Arc,
    },
    time::{SystemTime, UNIX_EPOCH},
};

use axum::{
    extract::{Request, State},
    http::Method,
    middleware::Next,
    response::Response,
    Json,
};
use schemars::JsonSchema;
use serde::Serialize;

use super::Shared;

/// Paths whose successful non-GET requests change configuration.
pub const CONFIG_PATHS: &[&str] = &[
    "/operator/mappings",
    "/operator/active-configuration",
    "/operator/sequence",
    "/operator/abort-config",
    "/operator/calibrate",
    "/admin/sql",
];

/// Creates a new counter seeded from the current time, so a servo restart
/// always produces a version different from before the restart.
pub fn new_config_version() -> Arc<AtomicU64> {
    let now_ms = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0);
    Arc::new(AtomicU64::new(now_ms))
}

/// Returns true if this request is a write to a configuration path.
fn changes_config(method: &Method, path: &str) -> bool {
    method != Method::GET && CONFIG_PATHS.iter().any(|p| path.starts_with(p))
}

/// Middleware: bumps the config version after any successful config write.
pub async fn bump_config_version(
    State(shared): State<Shared>,
    request: Request,
    next: Next,
) -> Response {
    let changes = changes_config(request.method(), request.uri().path());
    let response = next.run(request).await;

    if changes && response.status().is_success() {
        shared.config_version.fetch_add(1, Ordering::Relaxed);
    }

    response
}

/// Response body for `GET /operator/config-version`.
#[derive(Serialize, JsonSchema)]
pub struct ConfigVersionResponse {
    /// The current config version.
    pub config_version: u64,
}

/// Route handler: returns the current config version (no database access).
pub async fn get_config_version(State(shared): State<Shared>) -> Json<ConfigVersionResponse> {
    Json(ConfigVersionResponse {
        config_version: shared.config_version.load(Ordering::Relaxed),
    })
}

#[cfg(test)]
mod tests {
    use axum::{
        body::Body,
        http::StatusCode,
        middleware::from_fn_with_state,
        routing::{get, post},
        Router,
    };
    use tower::ServiceExt;

    use super::*;
    use crate::server::Server;

    /// Router with stub routes standing in for the real ones, wrapped in the
    /// real middleware, same layering as in `Server::serve`.
    fn test_app() -> (Router, Shared) {
        let shared = Server::new(None).expect("volatile server").shared;
        let app = Router::new()
            .route("/operator/config-version", get(get_config_version))
            .route("/operator/mappings", post(|| async { StatusCode::OK }))
            .route("/operator/mappings", get(|| async { StatusCode::OK }))
            .route(
                "/operator/active-configuration",
                post(|| async { StatusCode::BAD_REQUEST }),
            )
            .route("/operator/run-sequence", post(|| async { StatusCode::OK }))
            .route("/operator/sequence", post(|| async { StatusCode::OK }))
            .layer(from_fn_with_state(shared.clone(), bump_config_version))
            .with_state(shared.clone());
        (app, shared)
    }

    async fn send(app: &Router, method: Method, path: &str) -> StatusCode {
        let request = Request::builder()
            .method(method)
            .uri(path)
            .body(Body::empty())
            .unwrap();
        app.clone().oneshot(request).await.unwrap().status()
    }

    fn version(shared: &Shared) -> u64 {
        shared.config_version.load(Ordering::Relaxed)
    }

    #[tokio::test]
    async fn successful_config_write_bumps_once() {
        let (app, shared) = test_app();
        let before = version(&shared);
        assert_eq!(
            send(&app, Method::POST, "/operator/mappings").await,
            StatusCode::OK
        );
        assert_eq!(version(&shared), before + 1);
    }

    #[tokio::test]
    async fn get_does_not_bump() {
        let (app, shared) = test_app();
        let before = version(&shared);
        send(&app, Method::GET, "/operator/mappings").await;
        assert_eq!(version(&shared), before);
    }

    #[tokio::test]
    async fn failed_write_does_not_bump() {
        let (app, shared) = test_app();
        let before = version(&shared);
        assert_eq!(
            send(&app, Method::POST, "/operator/active-configuration").await,
            StatusCode::BAD_REQUEST
        );
        assert_eq!(version(&shared), before);
    }

    #[tokio::test]
    async fn non_config_write_does_not_bump() {
        let (app, shared) = test_app();
        let before = version(&shared);
        send(&app, Method::POST, "/operator/run-sequence").await;
        assert_eq!(version(&shared), before);
    }

    #[tokio::test]
    async fn unknown_route_does_not_bump() {
        let (app, shared) = test_app();
        let before = version(&shared);
        // 404 from the router: not a success, so no bump.
        assert_eq!(
            send(&app, Method::DELETE, "/operator/abort-config").await,
            StatusCode::NOT_FOUND
        );
        assert_eq!(version(&shared), before);
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn concurrent_writes_are_all_counted() {
        let (app, shared) = test_app();
        let before = version(&shared);
        let tasks: Vec<_> = (0..200)
            .map(|_| {
                let app = app.clone();
                tokio::spawn(async move { send(&app, Method::POST, "/operator/sequence").await })
            })
            .collect();
        for task in tasks {
            assert_eq!(task.await.unwrap(), StatusCode::OK);
        }
        assert_eq!(version(&shared), before + 200);
    }

    #[tokio::test]
    async fn endpoint_returns_current_version() {
        let (app, shared) = test_app();
        send(&app, Method::POST, "/operator/mappings").await;
        let response = app
            .clone()
            .oneshot(
                Request::builder()
                    .uri("/operator/config-version")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(response.status(), StatusCode::OK);
        let bytes = axum::body::to_bytes(response.into_body(), 1024)
            .await
            .unwrap();
        let json: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(json["config_version"].as_u64(), Some(version(&shared)));
    }

    #[test]
    fn restart_produces_new_version() {
        let a = new_config_version().load(Ordering::Relaxed);
        std::thread::sleep(std::time::Duration::from_millis(2));
        let b = new_config_version().load(Ordering::Relaxed);
        assert_ne!(a, b);
    }
}
