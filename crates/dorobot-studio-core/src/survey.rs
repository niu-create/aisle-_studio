//! Project-owned survey exposures. Each complete import is published by one directory rename.
use anyhow::{bail, Context, Result};
use image::{DynamicImage, ImageDecoder, ImageFormat, ImageReader};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::{
    fs,
    io::{Cursor, Write},
    path::{Path, PathBuf},
};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Photo {
    pub id: String,
    pub filename: String,
    pub format: String,
    pub width: u32,
    pub height: u32,
    pub sha256: String,
}

pub struct Survey {
    root: PathBuf,
}

impl Survey {
    pub fn new(root: PathBuf) -> Self {
        Self { root }
    }

    fn photos(&self) -> PathBuf {
        self.root.join("photos")
    }

    // Asset revisions use the oriented image dimensions to validate their marks,
    // even after the image itself is no longer in the library.
    fn photo_metadata(&self, id: &str) -> PathBuf {
        self.root.join("photo-metadata").join(format!("{id}.json"))
    }

    pub fn delete_photo(&self, photo: &Photo) -> Result<()> {
        if photo.id.len() != 64 || !photo.id.bytes().all(|c| c.is_ascii_hexdigit()) {
            bail!("Invalid source photo ID");
        }
        let root = self.photos();
        let dir = root.join(&photo.id);
        if !fs::symlink_metadata(&dir)?.is_dir() {
            bail!("Invalid survey photo directory");
        }
        let record = fs::read(dir.join("photo.json"))?;
        if serde_json::from_slice::<Photo>(&record)? != *photo {
            bail!("Stored survey photo identity differs");
        }
        // Never delete an unrelated file or follow a link in an import directory.
        for entry in fs::read_dir(&dir)? {
            let entry = entry?;
            if !entry.file_type()?.is_file()
                || !matches!(
                    entry.file_name().to_str(),
                    Some("photo.json" | "original.jpg" | "original.png" | "thumbnail.png"
                        | "preview.png" | "room.json" | "mapping-notes.json")
                )
            {
                bail!("Unexpected file in the photo directory");
            }
        }
        let metadata = self.photo_metadata(&photo.id);
        fs::create_dir_all(self.root.join("photo-metadata"))?;
        let mut tmp = tempfile::NamedTempFile::new_in(&self.root)?;
        tmp.write_all(&record)?;
        tmp.persist(metadata)?;

        // Unpublish the whole import at once, so list() never sees a partial photo.
        let retired = tempfile::tempdir_in(root)?;
        fs::rename(dir, retired.path().join("photo"))?;
        retired.close()?;
        Ok(())
    }

    pub fn list(&self) -> Result<Vec<Photo>> {
        let root = self.photos();
        if !root.exists() {
            return Ok(Vec::new());
        }
        let mut photos = Vec::new();
        for entry in fs::read_dir(root)? {
            let entry = entry?;
            if entry.file_name().to_string_lossy().starts_with('.') || !entry.file_type()?.is_dir()
            {
                continue;
            }
            let photo: Photo = serde_json::from_slice(&fs::read(entry.path().join("photo.json"))?)?;
            if entry.file_name().to_str() != Some(&photo.id) {
                bail!("Survey photo record has the wrong ID");
            }
            photos.push(photo);
        }
        photos.sort_by(|a, b| (&a.filename, &a.id).cmp(&(&b.filename, &b.id)));
        Ok(photos)
    }

    pub fn import(&self, path: &Path) -> Result<Photo> {
        let filename = path
            .file_name()
            .context("Select a photo file")?
            .to_string_lossy()
            .into_owned();
        let bytes = fs::read(path).with_context(|| format!("Read {filename}"))?;
        let format = image::guess_format(&bytes).context("Select a JPEG or PNG photo")?;
        let ext = match format {
            ImageFormat::Jpeg => "jpg",
            ImageFormat::Png => "png",
            _ => bail!("Select a JPEG or PNG photo"),
        };
        let sha256 = format!("{:x}", Sha256::digest(&bytes));
        let mut identity = Sha256::new();
        identity.update(sha256.as_bytes());
        identity.update(filename.as_bytes());
        let id = format!("{:x}", identity.finalize());
        let root = self.photos();
        fs::create_dir_all(&root)?;
        let dest = root.join(&id);
        let reopen = || -> Result<Photo> {
            let photo: Photo = serde_json::from_slice(&fs::read(dest.join("photo.json"))?)?;
            if photo.sha256 != sha256 || photo.id != id {
                bail!("Stored survey photo identity differs");
            }
            Ok(photo)
        };
        if dest.exists() {
            return reopen();
        }
        let mut decoder = ImageReader::with_format(Cursor::new(&bytes), format).into_decoder()?;
        let orientation = decoder.orientation()?;
        let mut image = DynamicImage::from_decoder(decoder)?;
        image.apply_orientation(orientation);
        let photo = Photo {
            id: id.clone(),
            filename,
            format: ext.into(),
            width: image.width(),
            height: image.height(),
            sha256: sha256.clone(),
        };
        let staging = tempfile::tempdir_in(&root)?;
        fs::write(staging.path().join(format!("original.{ext}")), &bytes)?;
        image
            .thumbnail(1200.min(photo.width), 900.min(photo.height))
            .to_rgb8()
            .save(staging.path().join("preview.png"))?;
        image
            .thumbnail(144.min(photo.width), 96.min(photo.height))
            .to_rgb8()
            .save(staging.path().join("thumbnail.png"))?;
        fs::write(
            staging.path().join("photo.json"),
            serde_json::to_vec_pretty(&photo)?,
        )?;
        match fs::rename(staging.path(), &dest) {
            Ok(()) => Ok(photo),
            Err(_) if dest.is_dir() => reopen(),
            Err(err) => Err(err.into()),
        }
    }

    pub fn room(&self, photo: &Photo) -> Result<String> {
        self.photo_text(photo, "room.json")
    }

    pub fn mapping_notes(&self, photo: &Photo) -> Result<String> {
        self.photo_text(photo, "mapping-notes.json")
    }

    fn photo_text(&self, photo: &Photo, key: &str) -> Result<String> {
        let path = self.photos().join(&photo.id).join(key);
        match fs::read(path) {
            Ok(bytes) => Ok(serde_json::from_slice(&bytes)?),
            Err(err) if err.kind() == std::io::ErrorKind::NotFound => Ok(String::new()),
            Err(err) => Err(err.into()),
        }
    }

    pub fn assign_room(&self, photo: &Photo, name: &str) -> Result<()> {
        let room = name.trim();
        if room.chars().any(char::is_control) {
            bail!("Use a single-line room name");
        }
        self.save_photo_text(photo, "room.json", room)
    }

    pub fn save_mapping_notes(&self, photo: &Photo, notes: &str) -> Result<()> {
        if notes.contains('\0') || notes.chars().count() > 1000 {
            bail!("建图要求请控制在 1000 个字符内。");
        }
        if self.mapping_notes(photo)? == notes {
            return Ok(());
        }
        self.save_photo_text(photo, "mapping-notes.json", notes)
    }

    fn save_photo_text(&self, photo: &Photo, key: &str, value: &str) -> Result<()> {
        let folder = self.photos().join(&photo.id);
        let mut tmp = tempfile::NamedTempFile::new_in(&folder)?;
        tmp.write_all(&serde_json::to_vec(value)?)?;
        tmp.as_file().sync_all()?;
        tmp.persist(folder.join(key))?;
        Ok(())
    }

    pub fn original_path(&self, photo: &Photo) -> PathBuf {
        self.photos().join(&photo.id).join(format!("original.{}", photo.format))
    }

    pub fn preview(&self, photo: &Photo, thumbnail: bool) -> Result<image::RgbImage> {
        let name = if thumbnail {
            "thumbnail.png"
        } else {
            "preview.png"
        };
        Ok(image::open(self.photos().join(&photo.id).join(name))?.to_rgb8())
    }
}

/// Strip a trailing numeric copy suffix like ` (2)` or ` (12)` so repeated
/// auto-numbering produces `Room`, `Room (2)`, `Room (3)` instead of `Room (2) (2)`.
pub(crate) fn strip_numeric_suffix(name: &str) -> &str {
    let trimmed = name.trim();
    if let Some(without_close) = trimmed.strip_suffix(')') {
        if let Some((head, digits)) = without_close.rsplit_once(" (") {
            if !head.trim().is_empty()
                && !digits.is_empty()
                && digits.bytes().all(|b| b.is_ascii_digit())
            {
                return head.trim_end();
            }
        }
    }
    trimmed
}

/// Check whether `name` collides (trimmed, case-insensitive) with any existing `(id, name)`
/// entry whose `id != exclude_id`.
pub(crate) fn has_duplicate_name<'a>(
    name: &str,
    exclude_id: &str,
    items: impl IntoIterator<Item = (&'a str, &'a str)>,
) -> bool {
    let needle = name.trim().to_lowercase();
    if needle.is_empty() {
        return false;
    }
    items
        .into_iter()
        .any(|(id, existing)| id != exclude_id && existing.trim().to_lowercase() == needle)
}

/// Return `desired` if unique among `existing` (trimmed, case-insensitive), or append
/// a sequential numeric suffix `(2)`, `(3)`, ... after stripping any existing `(N)` suffix.
pub(crate) fn disambiguate_unique_name<'a>(
    desired: &str,
    fallback: &str,
    existing: impl IntoIterator<Item = &'a str>,
) -> String {
    let base = desired.trim();
    let base = if base.is_empty() { fallback } else { base };
    let taken: std::collections::HashSet<String> = existing
        .into_iter()
        .map(|n| n.trim().to_lowercase())
        .collect();
    if !taken.contains(&base.to_lowercase()) {
        return base.to_owned();
    }
    let stem = strip_numeric_suffix(base);
    for idx in 2..=9999 {
        let cand = format!("{stem} ({idx})");
        if !taken.contains(&cand.to_lowercase()) {
            return cand;
        }
    }
    format!("{stem} ({})", std::process::id())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unique_name_disambiguation_avoids_nested_suffixes_and_checks_case() {
        let taken = ["办公室", "办公室 (2)", "My Room"];
        assert_eq!(disambiguate_unique_name("办公室", "Room", taken), "办公室 (3)");
        assert_eq!(disambiguate_unique_name("办公室 (2)", "Room", taken), "办公室 (3)");
        assert_eq!(disambiguate_unique_name("my room", "Room", taken), "my room (2)");
        assert_eq!(disambiguate_unique_name("新房间", "Room", taken), "新房间");
        assert!(has_duplicate_name("  MY ROOM ", "id-2", [("id-1", "My Room")]));
        assert!(!has_duplicate_name("My Room", "id-1", [("id-1", "My Room")]));
    }

    #[test]
    fn delete_removes_only_selected_import_and_allows_reimport() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let project = dir.path().join("project");
        let store = Survey::new(project.clone());
        let source = dir.path().join("table.png");
        image::RgbImage::new(32, 16).save(&source)?;
        let first = store.import(&source)?;
        store.assign_room(&first, "A")?;
        let copy = dir.path().join("other.png");
        fs::copy(&source, &copy)?;
        let second = store.import(&copy)?;
        let mut invalid = first.clone();
        invalid.id = "../outside".into();
        assert!(store.delete_photo(&invalid).is_err());
        invalid.id = second.id.clone();
        assert!(store.delete_photo(&invalid).is_err());
        assert_eq!(store.list()?.len(), 2);

        store.delete_photo(&first)?;
        assert_eq!(fs::read(&source)?, fs::read(&copy)?);
        assert!(!store.original_path(&first).exists());
        assert!(store.preview(&first, true).is_err());
        assert!(store.preview(&first, false).is_err());
        let store = Survey::new(project);
        assert_eq!(store.list()?, vec![second.clone()]);
        assert!(store.preview(&second, true).is_ok());
        store.delete_photo(&second)?;
        assert!(store.list()?.is_empty());
        assert_eq!(store.import(&source)?, first);
        assert_eq!(store.room(&first)?, "");
        assert_eq!(store.preview(&first, false)?.width(), 32);
        assert_eq!(store.list()?, vec![first]);
        Ok(())
    }

    #[test]
    fn originals_and_previews_survive_source_relocation_and_duplicate_imports() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let project = dir.path().join("project");
        let store = Survey::new(project.clone());
        for (ext, format) in [("png", ImageFormat::Png), ("jpg", ImageFormat::Jpeg)] {
            let source = dir.path().join(format!("table.{ext}"));
            image::RgbImage::from_pixel(64, 32, image::Rgb([25, 40, 61]))
                .save_with_format(&source, format)?;
            let p = store.import(&source)?;
            assert_eq!(p, store.import(&source)?);
            fs::rename(&source, source.with_extension("moved"))?;
            assert_eq!((p.width, p.height), (64, 32));
            assert_eq!(
                p.sha256,
                format!(
                    "{:x}",
                    Sha256::digest(fs::read(
                        store.photos().join(&p.id).join(format!("original.{ext}"))
                    )?)
                )
            );
            assert_eq!(store.preview(&p, false)?.width(), 64);
        }
        let invalid = dir.path().join("broken.jpg");
        fs::write(&invalid, b"corrupt")?;
        assert!(store.import(&invalid).is_err());
        assert_eq!(Survey::new(project).list()?.len(), 2);
        Ok(())
    }
}

pub mod asset;
pub mod mesh;
pub mod templates;
#[cfg(test)]
mod template_tests;
pub mod photo_room;
pub mod suggestion;
pub use image::RgbImage as PhotoPixels;
pub mod scene;
pub mod task;
