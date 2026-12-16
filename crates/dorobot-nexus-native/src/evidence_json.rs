//! Canonical JSON bytes shared with AISLE checkpoint and qualification readers.
use serde_json::{json, Value};

// Match Python json.dumps(sort_keys=True,separators=(",",":"),ensure_ascii=True), used by
// existing registrations and SSH signatures. Python renders small exponents with two digits.
pub fn canonical(v: &Value) -> String {
    match v {
        Value::Object(m) => {
            let mut keys = m.keys().collect::<Vec<_>>();
            keys.sort();
            format!(
                "{{{}}}",
                keys.into_iter()
                    .map(|k| format!("{}:{}", canonical(&json!(k)), canonical(&m[k])))
                    .collect::<Vec<_>>()
                    .join(",")
            )
        }
        Value::Array(a) => format!(
            "[{}]",
            a.iter().map(canonical).collect::<Vec<_>>().join(",")
        ),
        Value::String(_) => v
            .to_string()
            .chars()
            .map(|c| {
                if (' '..='~').contains(&c) {
                    c.to_string()
                } else {
                    c.encode_utf16(&mut [0; 2])
                        .iter()
                        .map(|n| format!("\\u{n:04x}"))
                        .collect()
                }
            })
            .collect(),
        Value::Number(n) if n.is_f64() => {
            let f = n.as_f64().unwrap();
            if f != 0. && (f.abs() < 0.0001 || f.abs() >= 1e16) {
                // serde_json's shortest representation rounds decimal ties to even, as CPython does.
                let shortest = n.to_string();
                if let Some((mantissa, exponent)) = shortest.split_once('e') {
                    format!("{mantissa}e{:+03}", exponent.parse::<i32>().unwrap())
                } else {
                    let abs = shortest.trim_start_matches('-');
                    let integer_len = abs.find('.').unwrap_or(abs.len());
                    let digits = abs.replace('.', "");
                    let first = digits.find(|c| c != '0').unwrap();
                    let significant = digits[first..].trim_end_matches('0');
                    let exponent = integer_len as i32 - first as i32 - 1;
                    let sign = if f < 0.0 { "-" } else { "" };
                    let fraction = &significant[1..];
                    let dot = if fraction.is_empty() { "" } else { "." };
                    format!("{sign}{}{dot}{fraction}e{exponent:+03}", &significant[..1])
                }
            } else {
                v.to_string()
            }
        }
        _ => v.to_string(),
    }
}
