use axum::{http::StatusCode, response::IntoResponse};

/// Any error that the server can throw in a route function.
#[derive(Debug)]
pub enum ServerError {
    /// Error originating from a SQL query.
    Sql(rusqlite::Error),

    /// Error that may be converted directly into a `Response`.
    Raw(String, StatusCode),
}

impl From<rusqlite::Error> for ServerError {
    fn from(error: rusqlite::Error) -> Self {
        ServerError::Sql(error)
    }
}

impl IntoResponse for ServerError {
    fn into_response(self) -> axum::response::Response {
        match self {
            Self::Sql(error) => (StatusCode::INTERNAL_SERVER_ERROR, error.to_string()),
            Self::Raw(message, status) => (status, message),
        }
        .into_response()
    }
}

/// A `Result` type containing a `ServerError` as its `Err` variant.
pub type ServerResult<T> = Result<T, ServerError>;

/// Converts any arbitrary error type into a standardized `ServerError::Raw`for
/// a bad request.
pub fn bad_request(message: impl ToString) -> ServerError {
    ServerError::Raw(message.to_string(), StatusCode::BAD_REQUEST)
}

/// Converts any arbitrary error type into a standardized `ServerError::Raw`
/// when a resource is not found.
pub fn not_found(message: impl ToString) -> ServerError {
    ServerError::Raw(message.to_string(), StatusCode::NOT_FOUND)
}

/// Converts any arbitrary error type into a standardized internal
/// `ServerError`.
pub fn internal(message: impl ToString) -> ServerError {
    ServerError::Raw(message.to_string(), StatusCode::INTERNAL_SERVER_ERROR)
}

#[cfg(test)]
mod tests {
    use ntest::timeout;

    use super::*;

    fn sqlite_error() -> rusqlite::Error {
        rusqlite::Connection::open_in_memory()
            .unwrap()
            .prepare("this is not valid sql")
            .unwrap_err()
    }

    #[test]
    fn bad_request_uses_the_bad_request_status() {
        let error = bad_request("missing field");

        match error {
            ServerError::Raw(message, status) => {
                assert_eq!(message, "missing field");
                assert_eq!(status, StatusCode::BAD_REQUEST);
            }
            other => panic!("expected a Raw error, got {other:?}"),
        }
    }

    #[test]
    fn bad_request_stringifies_arbitrary_values() {
        let error = bad_request(42);

        assert!(matches!(error, ServerError::Raw(ref message, _) if message == "42"));
    }

    #[test]
    fn not_found_uses_the_not_found_status() {
        let error = not_found("no such sequence");

        match error {
            ServerError::Raw(message, status) => {
                assert_eq!(message, "no such sequence");
                assert_eq!(status, StatusCode::NOT_FOUND);
            }
            other => panic!("expected a Raw error, got {other:?}"),
        }
    }

    #[test]
    fn not_found_accepts_owned_strings() {
        let error = not_found(String::from("missing"));

        assert!(matches!(error, ServerError::Raw(ref message, _) if message == "missing"));
    }

    #[test]
    fn internal_uses_the_internal_server_error_status() {
        let error = internal("database failure");

        match error {
            ServerError::Raw(message, status) => {
                assert_eq!(message, "database failure");
                assert_eq!(status, StatusCode::INTERNAL_SERVER_ERROR);
            }
            other => panic!("expected a Raw error, got {other:?}"),
        }
    }

    #[test]
    fn internal_preserves_formatted_messages() {
        let error = internal(format!("failed with {}", 7));

        assert!(matches!(error, ServerError::Raw(ref message, _) if message == "failed with 7"));
    }

    #[test]
    fn sqlite_errors_convert_to_the_sql_variant() {
        let error = ServerError::from(sqlite_error());

        assert!(matches!(error, ServerError::Sql(_)));
    }

    #[test]
    fn converted_sqlite_errors_report_an_internal_error() {
        let response = ServerError::from(sqlite_error()).into_response();

        assert_eq!(response.status(), StatusCode::INTERNAL_SERVER_ERROR);
    }

    #[tokio::test]
    #[timeout(5000)]
    async fn sql_errors_render_their_message() {
        let message = sqlite_error().to_string();
        let response = ServerError::Sql(sqlite_error()).into_response();
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();

        assert_eq!(body.as_ref(), message.as_bytes());
    }

    #[tokio::test]
    #[timeout(5000)]
    async fn raw_errors_render_their_status_and_message() {
        let response = bad_request("bad input").into_response();
        let status = response.status();
        let body = axum::body::to_bytes(response.into_body(), usize::MAX)
            .await
            .unwrap();

        assert_eq!(status, StatusCode::BAD_REQUEST);
        assert_eq!(body.as_ref(), b"bad input");
    }
}
