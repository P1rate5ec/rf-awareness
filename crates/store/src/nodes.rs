//! Node registry: id, name, position, Ed25519 public key, revocation.

use rfn_types::{GeoPoint, NodeId};
use serde::Serialize;
use sqlx::Row;

use crate::{Result, Store, node_hex};

/// A node to register or update.
#[derive(Clone, Debug)]
pub struct NewNode {
    pub id: NodeId,
    pub name: String,
    pub position: Option<GeoPoint>,
    pub public_key: [u8; 32],
}

/// A node as stored. `id` and `public_key` are lowercase hex.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct NodeRecord {
    pub id: String,
    pub name: String,
    pub lat_e7: Option<i32>,
    pub lon_e7: Option<i32>,
    pub alt_dm: Option<i32>,
    pub public_key: String,
    pub revoked: bool,
    pub last_seen_ns: Option<i64>,
}

fn row_to_node(r: sqlx::sqlite::SqliteRow) -> Result<NodeRecord> {
    let pk: Vec<u8> = r.try_get("public_key")?;
    Ok(NodeRecord {
        id: r.try_get("id")?,
        name: r.try_get("name")?,
        lat_e7: r.try_get("lat_e7")?,
        lon_e7: r.try_get("lon_e7")?,
        alt_dm: r.try_get("alt_dm")?,
        public_key: hex::encode(pk),
        revoked: r.try_get::<i64, _>("revoked")? != 0,
        last_seen_ns: r.try_get("last_seen_ns")?,
    })
}

impl Store {
    /// Insert or update a node. Does not change `revoked` (use [`Store::revoke_node`]).
    pub async fn upsert_node(&self, n: &NewNode) -> Result<()> {
        sqlx::query(
            "INSERT INTO nodes (id, name, lat_e7, lon_e7, alt_dm, public_key) VALUES (?, ?, ?, ?, ?, ?) \
             ON CONFLICT (id) DO UPDATE SET name = excluded.name, lat_e7 = excluded.lat_e7, \
             lon_e7 = excluded.lon_e7, alt_dm = excluded.alt_dm, public_key = excluded.public_key",
        )
        .bind(node_hex(&n.id))
        .bind(&n.name)
        .bind(n.position.map(|p| p.lat_e7))
        .bind(n.position.map(|p| p.lon_e7))
        .bind(n.position.and_then(|p| p.alt_dm))
        .bind(n.public_key.as_slice())
        .execute(&self.pool)
        .await?;
        Ok(())
    }

    /// Revoke a node (stolen or decommissioned). Audited. Later events from it are refused.
    pub async fn revoke_node(
        &self,
        id: &NodeId,
        actor: &str,
        reason: &str,
        now_ns: i64,
    ) -> Result<bool> {
        let hexid = node_hex(id);
        self.append_audit(
            now_ns,
            actor,
            "node.revoke",
            &format!("node:{hexid}"),
            reason,
        )
        .await?;
        let r = sqlx::query("UPDATE nodes SET revoked = 1 WHERE id = ?")
            .bind(hexid)
            .execute(&self.pool)
            .await?;
        Ok(r.rows_affected() > 0)
    }

    pub async fn list_nodes(&self) -> Result<Vec<NodeRecord>> {
        let rows = sqlx::query("SELECT * FROM nodes ORDER BY name, id")
            .fetch_all(&self.pool)
            .await?;
        rows.into_iter().map(row_to_node).collect()
    }

    pub async fn get_node(&self, id: &NodeId) -> Result<Option<NodeRecord>> {
        let r = sqlx::query("SELECT * FROM nodes WHERE id = ?")
            .bind(node_hex(id))
            .fetch_optional(&self.pool)
            .await?;
        r.map(row_to_node).transpose()
    }
}
