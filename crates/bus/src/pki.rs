//! Small private CA for the Zenoh TLS links (plan 4.4, security layer 1).
//!
//! - CA: self-signed ECDSA P-256, default 5 years.
//! - Leaf certs: ECDSA P-256, CN = NodeId hex (the ACL subject), 90-day validity by default,
//!   backdated one hour for clock skew. Node certs are client certs; server certs carry
//!   DNS/IP SANs and both server and client auth (routers may also connect out).
//!
//! Keys are generated with rcgen's `ring` backend (TODO(phase2/FIPS): switch to the
//! `aws_lc_rs`/`fips` backend together with the rustls provider, see README).
//! TODO(phase1): revocation (CRL or short validity + re-issue job); today revocation is done
//! at the envelope layer by removing the node's Ed25519 key from the server key store.

use crate::BusError;
use crate::keys::node_hex;
use rcgen::{
    BasicConstraints, CertificateParams, DistinguishedName, DnType, ExtendedKeyUsagePurpose, IsCa,
    Issuer, KeyPair, KeyUsagePurpose, SanType,
};
use rfn_types::NodeId;
use std::path::{Path, PathBuf};
use time::{Duration, OffsetDateTime};

/// Default leaf certificate lifetime.
pub const LEAF_VALIDITY: Duration = Duration::days(90);
/// Default CA lifetime.
pub const CA_VALIDITY: Duration = Duration::days(5 * 365);

/// A PEM certificate and its PKCS#8 PEM private key.
#[derive(Clone)]
pub struct CertKey {
    pub cert_pem: String,
    pub key_pem: String,
    pub not_after: OffsetDateTime,
}

impl std::fmt::Debug for CertKey {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CertKey")
            .field("not_after", &self.not_after)
            .finish_non_exhaustive()
    }
}

/// Paths of a written certificate/key pair.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PemPaths {
    pub cert: PathBuf,
    pub key: PathBuf,
}

impl CertKey {
    /// Write `{stem}.pem` and `{stem}.key` into `dir` (key file mode 0600 on Unix).
    pub fn write(&self, dir: &Path, stem: &str) -> Result<PemPaths, BusError> {
        std::fs::create_dir_all(dir)?;
        let cert = dir.join(format!("{stem}.pem"));
        let key = dir.join(format!("{stem}.key"));
        std::fs::write(&cert, &self.cert_pem)?;
        write_private(&key, self.key_pem.as_bytes())?;
        Ok(PemPaths { cert, key })
    }
}

fn write_private(path: &Path, data: &[u8]) -> std::io::Result<()> {
    use std::io::Write;
    let mut opts = std::fs::OpenOptions::new();
    opts.write(true).create(true).truncate(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        opts.mode(0o600);
    }
    opts.open(path)?.write_all(data)
}

/// The private certificate authority.
pub struct Ca {
    issuer: Issuer<'static, KeyPair>,
    cert_pem: String,
    key_pem: String,
}

impl std::fmt::Debug for Ca {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Ca").finish_non_exhaustive()
    }
}

fn dn(cn: &str) -> DistinguishedName {
    let mut d = DistinguishedName::new();
    d.push(DnType::OrganizationName, "rfn");
    d.push(DnType::CommonName, cn);
    d
}

impl Ca {
    /// Generate a new CA named `name` valid for `validity`.
    pub fn generate(name: &str, validity: Duration) -> Result<Self, BusError> {
        let key = KeyPair::generate()?;
        let key_pem = key.serialize_pem();
        let now = OffsetDateTime::now_utc();
        let mut p = CertificateParams::default();
        p.distinguished_name = dn(name);
        p.is_ca = IsCa::Ca(BasicConstraints::Constrained(0));
        p.key_usages = vec![
            KeyUsagePurpose::KeyCertSign,
            KeyUsagePurpose::CrlSign,
            KeyUsagePurpose::DigitalSignature,
        ];
        p.not_before = now - Duration::hours(1);
        p.not_after = now + validity;
        let cert_pem = p.self_signed(&key)?.pem();
        Ok(Self {
            issuer: Issuer::new(p, key),
            cert_pem,
            key_pem,
        })
    }

    /// Load an existing CA from its PEM certificate and PEM private key.
    pub fn from_pem(cert_pem: &str, key_pem: &str) -> Result<Self, BusError> {
        let key = KeyPair::from_pem(key_pem)?;
        let issuer = Issuer::from_ca_cert_pem(cert_pem, key)?;
        Ok(Self {
            issuer,
            cert_pem: cert_pem.to_owned(),
            key_pem: key_pem.to_owned(),
        })
    }

    pub fn cert_pem(&self) -> String {
        self.cert_pem.clone()
    }

    /// CA certificate + key (keep the key offline in production).
    pub fn cert_key(&self) -> CertKey {
        CertKey {
            cert_pem: self.cert_pem(),
            key_pem: self.key_pem.clone(),
            not_after: OffsetDateTime::now_utc(),
        }
    }

    /// Write `ca.pem` (and `ca.key` when `with_key`) into `dir`. Returns the cert path.
    pub fn write(&self, dir: &Path, with_key: bool) -> Result<PathBuf, BusError> {
        std::fs::create_dir_all(dir)?;
        let cert = dir.join("ca.pem");
        std::fs::write(&cert, self.cert_pem())?;
        if with_key {
            write_private(&dir.join("ca.key"), self.key_pem.as_bytes())?;
        }
        Ok(cert)
    }

    fn issue(
        &self,
        cn: &str,
        sans: Vec<SanType>,
        eku: Vec<ExtendedKeyUsagePurpose>,
        validity: Duration,
    ) -> Result<CertKey, BusError> {
        let key = KeyPair::generate()?;
        let now = OffsetDateTime::now_utc();
        let mut p = CertificateParams::default();
        p.distinguished_name = dn(cn);
        p.subject_alt_names = sans;
        p.is_ca = IsCa::ExplicitNoCa;
        p.key_usages = vec![KeyUsagePurpose::DigitalSignature];
        p.extended_key_usages = eku;
        p.use_authority_key_identifier_extension = true;
        p.not_before = now - Duration::hours(1);
        p.not_after = now + validity;
        let cert = p.signed_by(&key, &self.issuer)?;
        Ok(CertKey {
            cert_pem: cert.pem(),
            key_pem: key.serialize_pem(),
            not_after: p.not_after,
        })
    }

    /// Client certificate for a hub/node: CN = node hex.
    pub fn issue_node(&self, node: &NodeId, validity: Duration) -> Result<CertKey, BusError> {
        self.issue(
            &node_hex(node),
            vec![],
            vec![ExtendedKeyUsagePurpose::ClientAuth],
            validity,
        )
    }

    /// Server (router) certificate: CN = server node hex, SANs = DNS names / IP addresses.
    pub fn issue_server(
        &self,
        node: &NodeId,
        sans: &[&str],
        validity: Duration,
    ) -> Result<CertKey, BusError> {
        let sans = sans
            .iter()
            .map(|s| match s.parse::<std::net::IpAddr>() {
                Ok(ip) => Ok(SanType::IpAddress(ip)),
                Err(_) => Ok(SanType::DnsName((*s).try_into()?)),
            })
            .collect::<Result<Vec<_>, rcgen::Error>>()?;
        self.issue(
            &node_hex(node),
            sans,
            vec![
                ExtendedKeyUsagePurpose::ServerAuth,
                ExtendedKeyUsagePurpose::ClientAuth,
            ],
            validity,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use x509_parser::prelude::*;

    fn parse(pem: &str) -> Vec<u8> {
        let (_, p) = parse_x509_pem(pem.as_bytes()).unwrap();
        p.contents
    }

    fn cn(der: &[u8]) -> String {
        let (_, c) = X509Certificate::from_der(der).unwrap();
        c.subject()
            .iter_common_name()
            .next()
            .unwrap()
            .as_str()
            .unwrap()
            .to_owned()
    }

    #[test]
    fn node_cert_cn_validity_and_chain() {
        let ca = Ca::generate("rfn test CA", CA_VALIDITY).unwrap();
        let node = NodeId([0xab; 16]);
        let leaf = ca.issue_node(&node, LEAF_VALIDITY).unwrap();
        let ca_der = parse(&ca.cert_pem());
        let leaf_der = parse(&leaf.cert_pem);
        let (_, ca_x) = X509Certificate::from_der(&ca_der).unwrap();
        let (_, x) = X509Certificate::from_der(&leaf_der).unwrap();
        assert_eq!(cn(&leaf_der), "abababababababababababababababab");
        let v = x.validity();
        let days = (v.not_after.timestamp() - v.not_before.timestamp()) / 86_400;
        assert_eq!(days, 90, "90 days + 1 h backdate rounds down to 90");
        assert!(v.is_valid());
        assert!(!x.is_ca());
        assert!(ca_x.is_ca());
        assert_eq!(x.issuer(), ca_x.subject());
        x.verify_signature(Some(ca_x.public_key())).unwrap();
        let eku = x.extended_key_usage().unwrap().unwrap().value;
        assert!(eku.client_auth && !eku.server_auth);
    }

    #[test]
    fn server_cert_sans() {
        let ca = Ca::generate("rfn test CA", CA_VALIDITY).unwrap();
        let s = ca
            .issue_server(&NodeId([1; 16]), &["localhost", "127.0.0.1"], LEAF_VALIDITY)
            .unwrap();
        let der = parse(&s.cert_pem);
        let (_, x) = X509Certificate::from_der(&der).unwrap();
        let san = x.subject_alternative_name().unwrap().unwrap().value;
        assert!(
            san.general_names
                .iter()
                .any(|g| matches!(g, GeneralName::DNSName("localhost")))
        );
        assert!(
            san.general_names
                .iter()
                .any(|g| matches!(g, GeneralName::IPAddress(b) if *b == [127, 0, 0, 1]))
        );
        let eku = x.extended_key_usage().unwrap().unwrap().value;
        assert!(eku.server_auth && eku.client_auth);
    }

    #[test]
    fn reload_ca_and_write_files() {
        let ca = Ca::generate("rfn test CA", CA_VALIDITY).unwrap();
        let ck = ca.cert_key();
        let ca2 = Ca::from_pem(&ck.cert_pem, &ck.key_pem).unwrap();
        let leaf = ca2.issue_node(&NodeId([2; 16]), Duration::days(1)).unwrap();
        // Leaf issued by the reloaded CA verifies against the original CA cert.
        let ca_der = parse(&ca.cert_pem());
        let (_, ca_x) = X509Certificate::from_der(&ca_der).unwrap();
        let leaf_der = parse(&leaf.cert_pem);
        let (_, x) = X509Certificate::from_der(&leaf_der).unwrap();
        x.verify_signature(Some(ca_x.public_key())).unwrap();

        let dir = tempfile::tempdir().unwrap();
        let ca_path = ca.write(dir.path(), false).unwrap();
        assert!(ca_path.exists() && !dir.path().join("ca.key").exists());
        let paths = leaf.write(dir.path(), "node").unwrap();
        assert!(
            std::fs::read_to_string(&paths.cert)
                .unwrap()
                .starts_with("-----BEGIN CERTIFICATE-----")
        );
        assert!(
            std::fs::read_to_string(&paths.key)
                .unwrap()
                .contains("PRIVATE KEY")
        );
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            assert_eq!(
                std::fs::metadata(&paths.key).unwrap().permissions().mode() & 0o777,
                0o600
            );
        }
        // Debug never prints key material.
        assert!(!format!("{leaf:?}").contains("PRIVATE"));
    }
}
