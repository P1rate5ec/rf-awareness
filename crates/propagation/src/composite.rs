//! A base model plus extra loss terms supplied by other crates.

use crate::{PathInput, PathModel, PathResult, PropError, Validity};

/// An additional loss term (clutter, rain, atmospheric gas, vegetation, body loss ...).
pub trait ExtraLoss: Send + Sync {
    /// Component name used in [`PathResult::components`].
    fn name(&self) -> &str;
    /// Extra loss in dB (positive = more loss) for this path. `base` is the result so
    /// far: the base model plus any earlier terms.
    fn loss_db(&self, input: &PathInput, base: &PathResult) -> Result<f64, PropError>;
}

/// An [`ExtraLoss`] made from a closure.
pub struct FnLoss<F> {
    name: String,
    f: F,
}

impl<F> FnLoss<F>
where
    F: Fn(&PathInput, &PathResult) -> Result<f64, PropError> + Send + Sync,
{
    /// Names a closure so it can be used as a loss term.
    pub fn new(name: impl Into<String>, f: F) -> Self {
        Self {
            name: name.into(),
            f,
        }
    }
}

impl<F> ExtraLoss for FnLoss<F>
where
    F: Fn(&PathInput, &PathResult) -> Result<f64, PropError> + Send + Sync,
{
    fn name(&self) -> &str {
        &self.name
    }

    fn loss_db(&self, input: &PathInput, base: &PathResult) -> Result<f64, PropError> {
        (self.f)(input, base)
    }
}

/// A base [`PathModel`] with extra loss terms added in order. This is how ITM-derived
/// corrections, rain fade or clutter from other crates are combined with a model here.
pub struct Composite {
    name: String,
    base: Box<dyn PathModel>,
    extras: Vec<Box<dyn ExtraLoss>>,
}

impl Composite {
    /// Wraps a base model. The composite is named `<base>+extras`.
    pub fn new(base: impl PathModel + 'static) -> Self {
        let name = format!("{}+extras", base.name());
        Self {
            name,
            base: Box::new(base),
            extras: Vec::new(),
        }
    }

    /// Overrides the name.
    #[must_use]
    pub fn named(mut self, name: impl Into<String>) -> Self {
        self.name = name.into();
        self
    }

    /// Adds a loss term (trait object).
    #[must_use]
    pub fn with(mut self, extra: impl ExtraLoss + 'static) -> Self {
        self.extras.push(Box::new(extra));
        self
    }

    /// Adds a loss term from a closure.
    #[must_use]
    pub fn with_fn<F>(self, name: impl Into<String>, f: F) -> Self
    where
        F: Fn(&PathInput, &PathResult) -> Result<f64, PropError> + Send + Sync + 'static,
    {
        self.with(FnLoss::new(name, f))
    }
}

impl PathModel for Composite {
    fn name(&self) -> &str {
        &self.name
    }

    fn path_loss(&self, input: &PathInput) -> Result<PathResult, PropError> {
        let mut r = self.base.path_loss(input)?;
        for extra in &self.extras {
            let db = extra.loss_db(input, &r)?;
            if !db.is_finite() {
                return Err(PropError::Extra {
                    name: extra.name().to_string(),
                    reason: "returned a non-finite loss".into(),
                });
            }
            r.add(extra.name(), db);
        }
        Ok(r)
    }

    fn validity(&self) -> Validity {
        let mut v = self.base.validity();
        if !self.extras.is_empty() {
            let names: Vec<&str> = self.extras.iter().map(|e| e.name()).collect();
            v.notes = format!("{}; plus extra terms: {}", v.notes, names.join(", "));
        }
        v
    }
}
