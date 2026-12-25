//! UI-only translations. Keep saved identifiers, parameter keys and vehicle data intact.
use serde::{Deserialize, Serialize};
use std::{cell::Cell, collections::HashMap, sync::LazyLock};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Language {
    #[default]
    English,
    French,
    Russian,
    Chinese,
    German,
}

thread_local! { static CURRENT: Cell<Language> = const { Cell::new(Language::English) }; }

impl Language {
    pub const ALL: [Self; 5] = [
        Self::English,
        Self::French,
        Self::Russian,
        Self::Chinese,
        Self::German,
    ];

    pub fn native_name(self) -> &'static str {
        match self {
            Self::English => "English",
            Self::French => "Français",
            Self::Russian => "Русский",
            Self::Chinese => "简体中文",
            Self::German => "Deutsch",
        }
    }

    // Scope the selection to this app's UI pass, including nested panels.
    pub(crate) fn activate(self) -> LanguageGuard {
        LanguageGuard(CURRENT.replace(self))
    }
}

pub(crate) struct LanguageGuard(Language);
impl Drop for LanguageGuard {
    fn drop(&mut self) {
        CURRENT.set(self.0);
    }
}

// Each row is [French, Russian, Simplified Chinese, German].
type Catalog = HashMap<String, [String; 4]>;
static CATALOG: LazyLock<Catalog> =
    LazyLock::new(|| serde_json::from_str(include_str!("translations.json")).unwrap_or_default());

pub(crate) fn tr(key: &str) -> &str {
    let column = match CURRENT.get() {
        Language::English => return key,
        Language::French => 0,
        Language::Russian => 1,
        Language::Chinese => 2,
        Language::German => 3,
    };
    CATALOG
        .get(key)
        .map(|row| row[column].as_str())
        .unwrap_or(key)
}

#[test]
fn language_scope_and_catalog() {
    assert!(!CATALOG.is_empty());
    for row in CATALOG.values() {
        assert!(row.iter().all(|value| !value.trim().is_empty()));
    }
    for language in Language::ALL.into_iter().skip(1) {
        let _guard = language.activate();
        assert_ne!(tr("Language"), "Language");
        assert_eq!(tr("SYSID_THISMAV"), "SYSID_THISMAV");
    }
    assert_eq!(tr("Language"), "Language");
}
