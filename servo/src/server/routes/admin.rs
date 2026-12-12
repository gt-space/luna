use axum::{extract::State, Json};
use rusqlite::types::ValueRef;
use serde::{Deserialize, Serialize};

use crate::server::{self, error::internal, Shared};

#[allow(missing_docs)]
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct ExecuteSqlRequest {
    pub raw_sql: String,
}

#[allow(missing_docs)]
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct ExecuteSqlResponse {
    pub column_names: Vec<String>,
    pub rows: Vec<Vec<serde_json::Value>>,
}

/// A route function which executes an arbitrary SQL query
pub async fn execute_sql(
    State(shared): State<Shared>,
    Json(request): Json<ExecuteSqlRequest>,
) -> server::Result<Json<ExecuteSqlResponse>> {
    let database = shared.database.connection.lock().await;

    let mut sql = database.prepare(&request.raw_sql).map_err(internal)?;

    let column_names: Vec<String> = sql
        .column_names()
        .iter()
        .map(|name| name.to_string())
        .collect();

    let rows = sql
        .query_map([], |row| {
            Ok((0..column_names.len())
                .map(|c| match row.get_ref_unwrap(c) {
                    ValueRef::Null => serde_json::Value::Null,
                    ValueRef::Integer(value) => {
                        serde_json::Value::Number(serde_json::Number::from(value))
                    }
                    ValueRef::Real(value) => {
                        serde_json::Value::Number(serde_json::Number::from_f64(value).unwrap())
                    }
                    ValueRef::Text(value) => {
                        serde_json::Value::String(String::from_utf8_lossy(value).to_string())
                    }
                    ValueRef::Blob(value) => {
                        let byte_vec = value
                            .iter()
                            .map(|&n| serde_json::Value::Number(serde_json::Number::from(n)))
                            .collect();

                        serde_json::Value::Array(byte_vec)
                    }
                })
                .collect::<Vec<serde_json::Value>>())
        })
        .map_err(internal)?
        .collect::<std::result::Result<Vec<_>, _>>()
        .map_err(internal)?;

    Ok(Json(ExecuteSqlResponse { column_names, rows }))
}

#[cfg(test)]
mod tests {
    use ntest::timeout;

    use super::*;

    async fn shared_with_data() -> Shared {
        let shared = server::Server::new(None).unwrap().shared;
        shared
            .database
            .connection
            .lock()
            .await
            .execute_batch(
                "CREATE TABLE Things (id INTEGER, name TEXT);
                 INSERT INTO Things VALUES (1, 'alpha'), (2, 'beta');",
            )
            .unwrap();
        shared
    }

    #[tokio::test]
    #[timeout(5000)]
    async fn execute_sql_returns_column_names_and_rows() {
        let shared = shared_with_data().await;
        let request = ExecuteSqlRequest {
            raw_sql: String::from("SELECT id, name FROM Things ORDER BY id"),
        };

        let response = execute_sql(State(shared), Json(request)).await.unwrap();

        assert_eq!(response.column_names, ["id", "name"]);
        assert_eq!(
            response.rows,
            vec![
                vec![serde_json::json!(1), serde_json::json!("alpha")],
                vec![serde_json::json!(2), serde_json::json!("beta")],
            ]
        );
    }

    #[tokio::test]
    #[timeout(5000)]
    async fn execute_sql_reports_invalid_statements() {
        let shared = shared_with_data().await;
        let request = ExecuteSqlRequest {
            raw_sql: String::from("SELECT * FROM TableThatDoesNotExist"),
        };

        assert!(execute_sql(State(shared), Json(request)).await.is_err());
    }
}
