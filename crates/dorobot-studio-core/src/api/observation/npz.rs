//! Bounded reader for the stored and DEFLATE members of NumPy sensor packets.
//! Reads member sizes from the ZIP central directory (NumPy can use ZIP64 local headers).
use anyhow::{bail, ensure, Context, Result};
use std::collections::BTreeMap;

const LIMIT: usize = 12_000_000;

fn field(bytes: &[u8], at: usize, n: usize) -> Result<usize> {
    let data = bytes
        .get(at..at.checked_add(n).context("ZIP field overflow")?)
        .context("Truncated ZIP field")?;
    Ok(data
        .iter()
        .enumerate()
        .fold(0, |v, (i, b)| v | ((*b as usize) << (8 * i))))
}

pub(super) fn decode(bytes: &[u8]) -> Result<BTreeMap<String, Vec<u8>>> {
    let tail = bytes.len().saturating_sub(65557);
    let eocd = tail
        + bytes[tail..]
            .windows(4)
            .rposition(|w| w == b"PK\x05\x06")
            .context("Missing NPZ directory")?;
    ensure!(
        field(bytes, eocd + 4, 4)? == 0 && field(bytes, eocd + 10, 2)? == 5,
        "Expected five channels in a single NPZ archive"
    );
    let mut at = field(bytes, eocd + 16, 4)?;
    let mut output = BTreeMap::new();
    let mut total = 0;
    for _ in 0..5 {
        ensure!(
            bytes.get(at..at + 4) == Some(b"PK\x01\x02"),
            "Invalid NPZ directory"
        );
        let method = field(bytes, at + 10, 2)?;
        let crc = field(bytes, at + 16, 4)? as u32;
        let packed = field(bytes, at + 20, 4)?;
        let size = field(bytes, at + 24, 4)?;
        ensure!(
            size <= LIMIT - total,
            "Sensor packet exceeds its size limit"
        );
        total += size;
        let len = field(bytes, at + 28, 2)?;
        let name = std::str::from_utf8(
            bytes
                .get(at + 46..at + 46 + len)
                .context("Truncated member name")?,
        )?;
        ensure!(
            matches!(
                name,
                "head.npy" | "left_wrist.npy" | "right_wrist.npy" | "encoders.npy" | "stamp_ns.npy"
            ),
            "Unexpected NPZ member"
        );
        let local = field(bytes, at + 42, 4)?;
        ensure!(
            bytes.get(local..local + 4) == Some(b"PK\x03\x04")
                && field(bytes, local + 6, 2)? & 1 == 0
                && field(bytes, local + 8, 2)? == method,
            "Invalid local member header"
        );
        let name_len = field(bytes, local + 26, 2)?;
        ensure!(
            bytes.get(local + 30..local + 30 + name_len) == Some(name.as_bytes()),
            "Mismatched member name"
        );
        let start = local + 30 + name_len + field(bytes, local + 28, 2)?;
        let data = bytes
            .get(start..start + packed)
            .context("Truncated member data")?;
        let raw = match method {
            0 => {
                ensure!(packed == size, "Invalid stored member size");
                data.to_vec()
            }
            8 => inflate(data, size)?,
            _ => bail!("Unsupported sensor packet compression"),
        };
        ensure!(crc32(&raw) == crc, "Corrupt {name}");
        ensure!(
            output.insert(name.to_owned(), raw).is_none(),
            "Duplicate channel"
        );
        at += 46 + len + field(bytes, at + 30, 2)? + field(bytes, at + 32, 2)?;
    }
    ensure!(at == eocd, "Invalid NPZ directory length");
    Ok(output)
}
fn crc32(data: &[u8]) -> u32 {
    static TABLE: std::sync::LazyLock<[u32; 256]> = std::sync::LazyLock::new(|| {
        std::array::from_fn(|n| {
            let mut x = n as u32;
            for _ in 0..8 {
                x = (x >> 1) ^ ((0u32.wrapping_sub(x & 1)) & 0xedb88320);
            }
            x
        })
    });
    !data.iter().fold(!0u32, |crc, &b| {
        (crc >> 8) ^ TABLE[((crc ^ b as u32) & 255) as usize]
    })
}

struct Bits<'a> {
    data: &'a [u8],
    offset: usize,
}
impl Bits<'_> {
    fn read(&mut self, n: usize) -> Result<usize> {
        ensure!(
            self.offset + n <= self.data.len() * 8,
            "Truncated DEFLATE stream"
        );
        let mut v = 0;
        for i in 0..n {
            v |= (((self.data[self.offset / 8] >> (self.offset % 8)) & 1) as usize) << i;
            self.offset += 1;
        }
        Ok(v)
    }
}

// Canonical Huffman codes in transmission order, per RFC 1951 section 3.2.2.
struct Huffman {
    counts: [usize; 16],
    symbols: Vec<usize>,
}
impl Huffman {
    fn new(lengths: &[usize]) -> Result<Self> {
        let mut counts = [0; 16];
        for &n in lengths {
            ensure!(n < 16, "Invalid Huffman length");
            if n > 0 {
                counts[n] += 1;
            }
        }
        let mut available = 1;
        for count in &counts[1..] {
            available *= 2;
            ensure!(available >= *count, "Oversubscribed Huffman tree");
            available -= count;
        }
        let mut symbols: Vec<_> = (0..lengths.len()).filter(|&i| lengths[i] > 0).collect();
        symbols.sort_by_key(|&i| (lengths[i], i));
        Ok(Self { counts, symbols })
    }
    fn symbol(&self, bits: &mut Bits) -> Result<usize> {
        let (mut first, mut code, mut index) = (0, 0, 0);
        for &count in &self.counts[1..] {
            code = (code << 1) | bits.read(1)?;
            if code >= first && code - first < count {
                return Ok(self.symbols[index + code - first]);
            }
            first = (first + count) << 1;
            index += count;
        }
        bail!("Invalid Huffman code")
    }
}

fn trees(bits: &mut Bits, kind: usize) -> Result<(Huffman, Huffman)> {
    if kind == 1 {
        let mut lit = [8; 288];
        lit[144..256].fill(9);
        lit[256..280].fill(7);
        return Ok((Huffman::new(&lit)?, Huffman::new(&[5; 32])?));
    }
    ensure!(kind == 2, "Reserved DEFLATE block");
    let nlit = 257 + bits.read(5)?;
    let ndist = 1 + bits.read(5)?;
    let ncode = 4 + bits.read(4)?;
    let mut lengths = [0; 19];
    for &i in &[
        16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15,
    ][..ncode]
    {
        lengths[i] = bits.read(3)?;
    }
    let tree = Huffman::new(&lengths)?;
    let mut definitions = Vec::new();
    while definitions.len() < nlit + ndist {
        let sym = tree.symbol(bits)?;
        let (value, repeats) = match sym {
            16 => (
                *definitions
                    .last()
                    .context("Missing preceding code length")?,
                3 + bits.read(2)?,
            ),
            17 => (0, 3 + bits.read(3)?),
            18 => (0, 11 + bits.read(7)?),
            _ => (sym, 1),
        };
        ensure!(
            definitions.len() + repeats <= nlit + ndist,
            "Too many code lengths"
        );
        definitions.resize(definitions.len() + repeats, value);
    }
    ensure!(definitions[256] > 0, "Missing DEFLATE end code");
    Ok((
        Huffman::new(&definitions[..nlit])?,
        Huffman::new(&definitions[nlit..])?,
    ))
}

fn inflate(data: &[u8], size: usize) -> Result<Vec<u8>> {
    const LENGTH: [usize; 29] = [
        3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115,
        131, 163, 195, 227, 258,
    ];
    let mut bits = Bits { data, offset: 0 };
    let mut out = Vec::with_capacity(size);
    loop {
        let last = bits.read(1)? != 0;
        let kind = bits.read(2)?;
        if kind == 0 {
            bits.offset = bits.offset.next_multiple_of(8);
            let n = bits.read(16)?;
            ensure!(
                bits.read(16)? == n ^ 65535 && n <= size - out.len(),
                "Invalid literal block"
            );
            let at = bits.offset / 8;
            out.extend_from_slice(data.get(at..at + n).context("Truncated literal block")?);
            bits.offset += n * 8;
        } else {
            let (literals, distances) = trees(&mut bits, kind)?;
            loop {
                match literals.symbol(&mut bits)? {
                    256 => break,
                    x @ 0..=255 => {
                        ensure!(
                            out.len() < size,
                            "Inflated member exceeds its declared size"
                        );
                        out.push(x as u8);
                    }
                    x @ 257..=285 => {
                        let i = x - 257;
                        let extra = if i == 28 { 0 } else { i.saturating_sub(4) / 4 };
                        let length = LENGTH[i] + bits.read(extra)?;
                        let d = distances.symbol(&mut bits)?;
                        ensure!(d < 30, "Invalid distance code");
                        let extra = (d / 2).saturating_sub(1);
                        let distance = if d < 4 {
                            1 + d
                        } else {
                            1 + ((2 + (d & 1)) << extra) + bits.read(extra)?
                        };
                        ensure!(
                            distance <= out.len() && length <= size - out.len(),
                            "Invalid back reference"
                        );
                        for _ in 0..length {
                            out.push(out[out.len() - distance]);
                        }
                    }
                    _ => bail!("Invalid length code"),
                }
            }
        }
        if last {
            break;
        }
    }
    ensure!(
        out.len() == size && bits.offset.div_ceil(8) == data.len(),
        "Invalid inflated member size"
    );
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn stored_fixed_and_dynamic_blocks_have_identical_bytes() {
        let expected = b"head-left_wrist-right_wrist-encoders-stamp_ns ".repeat(100);
        let mut raw = vec![1];
        let n = expected.len() as u16;
        raw.extend(n.to_le_bytes());
        raw.extend((!n).to_le_bytes());
        raw.extend(&expected);
        assert_eq!(inflate(&raw, expected.len()).unwrap(), expected);
        assert!(inflate(&raw, expected.len() - 1).is_err());
        let raw = [
            203, 72, 77, 76, 209, 205, 73, 77, 43, 137, 47, 47, 202, 44, 46, 209, 45, 202, 76, 207,
            128, 177, 83, 243, 146, 243, 83, 82, 139, 138, 117, 139, 75, 18, 115, 11, 226, 243,
            138, 21, 50, 70, 85, 143, 170, 30, 85, 61, 170, 122, 84, 245, 168, 234, 81, 213, 163,
            170, 71, 85, 143, 170, 30, 85, 61, 170, 122, 84, 245, 168, 234, 81, 213, 163, 170, 71,
            85, 15, 17, 213, 0,
        ];
        assert_eq!(inflate(&raw, expected.len()).unwrap(), expected);
        assert!(inflate(&raw, expected.len() - 1).is_err());
        let raw = [
            237, 202, 193, 9, 128, 48, 12, 64, 209, 85, 92, 32, 51, 149, 98, 163, 41, 104, 149, 36,
            224, 250, 61, 117, 8, 225, 223, 222, 225, 153, 214, 38, 151, 30, 89, 62, 239, 145, 226,
            253, 180, 101, 29, 251, 211, 212, 67, 34, 235, 253, 150, 17, 155, 177, 217, 108, 54,
            155, 205, 102, 179, 217, 108, 54, 155, 205, 102, 179, 127, 178, 39,
        ];
        assert_eq!(inflate(&raw, expected.len()).unwrap(), expected);
        assert!(inflate(&raw, expected.len() - 1).is_err());
    }
}
