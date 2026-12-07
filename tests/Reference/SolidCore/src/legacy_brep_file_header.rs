use solidcore::{Kernel, topology::{brep_data::BrepData, database_io::FileType}};

use super::row;

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let k = Kernel::default();
    let mut empty = BrepData::default();
    let ascii = empty.write_to_file(FileType::Ascii)?;
    let little = empty.write_to_file(FileType::Binary)?;
    let big = empty.write_to_file(FileType::ByteSwap)?;
    let ascii_end = ascii.iter().enumerate().filter(|(_, byte)| **byte == b'\n').nth(1).unwrap().0 + 1;
    let binary_end = 18;

    for (name, encoding, data, end) in [
        ("current-ascii", FileType::Ascii, &ascii, ascii_end),
        ("current-little", FileType::Binary, &little, binary_end),
        ("current-big", FileType::ByteSwap, &big, binary_end),
    ] {
        observe(&k, name, encoding, data, Some((42, end)))?;
    }

    let ascii_body = &ascii[ascii_end..];
    for (name, version, prefix) in [
        ("headerless", 30, &b""[..]),
        ("leading-lf", 30, &b"\n"[..]),
        ("before-healer", 38, &b"Version 38\n"[..]),
        ("crlf-signed", 45, &b"\nVersion +45\r\nHealer Version +3\r\n"[..]),
    ] {
        let data = [prefix, ascii_body].concat();
        observe(&k, name, FileType::Ascii, &data, Some((version, prefix.len())))?;
    }

    let mut alternate = little.clone();
    alternate[9] = b'Q';
    observe(&k, "binary-healer-tag", FileType::Binary, &alternate, Some((42, binary_end)))?;
    observe(&k, "short-binary-version", FileType::Binary, &little[..8], None)?;
    observe(&k, "short-binary-healer", FileType::Binary, &little[..17], None)?;
    observe(&k, "invalid-ascii-version", FileType::Ascii, b"Version here\n", None)?;
    observe(&k, "missing-ascii-healer", FileType::Ascii, b"Version 42\n", None)?;
    Ok(())
}

fn observe(k: &Kernel, name: &str, encoding: FileType, data: &[u8], header: Option<(u64, usize)>)
    -> Result<(), Box<dyn std::error::Error>>
{
    let actual = BrepData::read_from_file(k, data.to_vec(), encoding);
    let mut values = vec![f64::from(encoding.code())];
    if let Some((version, offset)) = header {
        let body = actual?;
        values.extend([1., version as f64, body.healer_version() as f64, offset as f64]);
        // Leave the first payload byte in the input so the managed reader can identify an omitted header.
        values.extend(data[..=offset].iter().copied().map(f64::from));
    } else {
        assert!(actual.is_err());
        values.push(0.);
        values.extend(data.iter().copied().map(f64::from));
    }
    row(name, values);
    Ok(())
}
