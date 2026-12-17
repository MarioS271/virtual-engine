//! Languages of the user interface.
//!
//! Every user-facing text is written once per language, side by side: inline with
//! `lang.pick("Deutsch", "English")`, or as a `Tr` where a text is stored as data (engine
//! presets, loads). Adding a language means adding an argument to `pick` and a field to `Tr`;
//! the compiler then points at every text that still needs it.

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Lang {
    De,
    En,
}

impl Lang {
    /// All languages, in the order the language switch shows them.
    pub const ALL: [Lang; 2] = [Lang::De, Lang::En];

    /// German when `LC_ALL`, `LC_MESSAGES` or `LANG` (the first one set) names German,
    /// English otherwise.
    pub fn from_env() -> Lang {
        let code = ["LC_ALL", "LC_MESSAGES", "LANG"].iter().filter_map(|k| std::env::var(k).ok()).find(|v| !v.is_empty());
        match code {
            Some(c) if c.starts_with("de") => Lang::De,
            _ => Lang::En,
        }
    }

    /// Position in `ALL`.
    pub fn index(self) -> usize {
        Self::ALL.iter().position(|&l| l == self).unwrap_or(0)
    }

    /// The language's name in itself, for the language switch.
    pub fn name(self) -> &'static str {
        self.pick("Deutsch", "English")
    }

    /// The text in this language.
    pub fn pick<'a>(self, de: &'a str, en: &'a str) -> &'a str {
        match self {
            Lang::De => de,
            Lang::En => en,
        }
    }

    /// `v` with `decimals` places and thousands separators, as this language writes numbers.
    pub fn number(self, v: f32, decimals: usize) -> String {
        let (thousands, point) = match self {
            Lang::De => ('.', ','),
            Lang::En => (',', '.'),
        };
        let s = format!("{v:.decimals$}");
        let (sign, s) = s.strip_prefix('-').map_or(("", s.as_str()), |rest| ("-", rest));
        let (int, frac) = s.split_once('.').map_or((s, None), |(i, f)| (i, Some(f)));
        let mut out = String::from(sign);
        for (i, ch) in int.chars().enumerate() {
            if i > 0 && (int.len() - i) % 3 == 0 {
                out.push(thousands);
            }
            out.push(ch);
        }
        if let Some(f) = frac {
            out.push(point);
            out.push_str(f);
        }
        out
    }
}

/// A text stored as data, in every language.
#[derive(Clone, Copy, Debug)]
pub struct Tr {
    pub de: &'static str,
    pub en: &'static str,
}

impl Tr {
    pub const fn new(de: &'static str, en: &'static str) -> Self {
        Self { de, en }
    }

    pub fn get(self, lang: Lang) -> &'static str {
        lang.pick(self.de, self.en)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_follow_the_language() {
        assert_eq!(Lang::De.number(1150.0, 0), "1.150");
        assert_eq!(Lang::En.number(1150.0, 0), "1,150");
        assert_eq!(Lang::De.number(2.54, 1), "2,5");
        assert_eq!(Lang::En.number(-1234567.0, 0), "-1,234,567");
    }
}
