//! WAV files: a dithered 16-bit writer and a reader for the usual formats.

use crate::RATE;
use crate::dsp::Rng;
use std::fs::File;
use std::io::{self, BufWriter, Seek, SeekFrom, Write};
use std::path::Path;

const HEADER: u32 = 44;
const FRAME_BYTES: u32 = 4;

pub struct WavWriter {
    file: BufWriter<File>,
    rng: Rng,
    /// Bytes of audio written so far.
    data: u32,
    closed: bool,
}

impl WavWriter {
    /// 16-bit stereo at RATE, dithered.
    pub fn create(path: &Path) -> io::Result<WavWriter> {
        let mut w = WavWriter {
            file: BufWriter::with_capacity(1 << 16, File::create(path)?),
            rng: Rng::new(0x57A7),
            data: 0,
            closed: false,
        };
        // Valid (and empty) from the start, in case nobody gets to close it.
        w.file.write_all(&header(0))?;
        Ok(w)
    }

    pub fn write(&mut self, frames: &[[f32; 2]]) -> io::Result<()> {
        for f in frames {
            let Some(data) = self.data.checked_add(FRAME_BYTES).filter(|d| *d <= u32::MAX - HEADER) else {
                return Err(io::Error::new(io::ErrorKind::FileTooLarge, "a WAV file cannot exceed 4 GB"));
            };
            let [l, r] = f.map(|x| {
                // Triangular dither, +-1 LSB: turns rounding distortion into steady, much fainter noise.
                let tpdf = self.rng.uni() - self.rng.uni();
                (x as f64 * 32767.0 + tpdf).round() as i16
            });
            self.file.write_all(&l.to_le_bytes())?;
            self.file.write_all(&r.to_le_bytes())?;
            self.data = data;
        }
        Ok(())
    }

    /// Patch the header sizes. Also done on drop.
    pub fn finish(mut self) -> io::Result<()> {
        self.close()
    }

    fn close(&mut self) -> io::Result<()> {
        if self.closed {
            return Ok(());
        }
        self.closed = true;
        let flushed = self.file.flush();
        // If the disk is full, the sizes describe what did fit.
        let file = self.file.get_mut();
        let there = file.seek(SeekFrom::End(0))?.saturating_sub(HEADER as u64);
        let data = there.min(self.data as u64) as u32 / FRAME_BYTES * FRAME_BYTES;
        file.seek(SeekFrom::Start(0))?;
        file.write_all(&header(data))?;
        file.seek(SeekFrom::End(0))?;
        flushed
    }
}

impl Drop for WavWriter {
    fn drop(&mut self) {
        let _ = self.close();
    }
}

fn header(data: u32) -> [u8; HEADER as usize] {
    let mut h = [0; HEADER as usize];
    let mut at = 0;
    let mut put = |b: &[u8]| {
        h[at..at + b.len()].copy_from_slice(b);
        at += b.len();
    };
    put(b"RIFF");
    put(&(HEADER - 8 + data).to_le_bytes());
    put(b"WAVEfmt ");
    put(&16u32.to_le_bytes());
    put(&1u16.to_le_bytes()); // PCM
    put(&2u16.to_le_bytes());
    put(&RATE.to_le_bytes());
    put(&(RATE * FRAME_BYTES).to_le_bytes());
    put(&(FRAME_BYTES as u16).to_le_bytes());
    put(&16u16.to_le_bytes());
    put(b"data");
    put(&data.to_le_bytes());
    h
}

/// A decoded file. Mono is copied to both channels; channels beyond the second are dropped.
#[derive(Clone, Debug)]
pub struct Wav {
    pub rate: u32,
    pub channels: u16,
    pub frames: Vec<[f32; 2]>,
}

/// Reads PCM (8, 16, 24, 32 bit) and float (32, 64 bit) files.
pub fn read(path: &Path) -> io::Result<Wav> {
    parse(&std::fs::read(path)?).map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))
}

fn parse(b: &[u8]) -> Result<Wav, &'static str> {
    if b.len() < 12 || &b[..4] != b"RIFF" || &b[8..12] != b"WAVE" {
        return Err("not a WAV file");
    }
    let u16_at = |i: usize| u16::from_le_bytes([b[i], b[i + 1]]);
    let u32_at = |i: usize| u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
    let mut format = None;
    let mut at = 12;
    while at + 8 <= b.len() {
        let size = u32_at(at + 4) as usize;
        let body = at + 8;
        // Recorders that were killed leave a data size that is too large.
        let end = body.saturating_add(size).min(b.len());
        match &b[at..at + 4] {
            b"fmt " if end - body >= 16 => {
                let mut tag = u16_at(body);
                if tag == 0xFFFE && end - body >= 26 {
                    tag = u16_at(body + 24); // extensible: the real tag starts the sub-format GUID
                }
                format = Some((tag, u16_at(body + 2), u32_at(body + 4), u16_at(body + 14)));
            }
            b"data" => {
                let (tag, channels, rate, bits) = format.ok_or("WAV data before its format")?;
                let decode: fn(&[u8]) -> f32 = match (tag, bits) {
                    (1, 8) => |s| (s[0] as f32 - 128.0) / 128.0,
                    (1, 16) => |s| i16::from_le_bytes([s[0], s[1]]) as f32 / 32768.0,
                    (1, 24) => |s| (i32::from_le_bytes([0, s[0], s[1], s[2]]) >> 8) as f32 / 8_388_608.0,
                    (1, 32) => |s| i32::from_le_bytes([s[0], s[1], s[2], s[3]]) as f32 / 2_147_483_648.0,
                    (3, 32) => |s| f32::from_le_bytes([s[0], s[1], s[2], s[3]]),
                    (3, 64) => |s| f64::from_le_bytes(s[..8].try_into().unwrap()) as f32,
                    _ => return Err("unsupported WAV encoding"),
                };
                if channels == 0 || rate == 0 {
                    return Err("broken WAV format header");
                }
                let width = bits as usize / 8;
                let right = if channels > 1 { width } else { 0 };
                let frames = b[body..end]
                    .chunks_exact(width * channels as usize)
                    .map(|f| [decode(f), decode(&f[right..])])
                    .collect();
                return Ok(Wav { rate, channels, frames });
            }
            _ => {}
        }
        at = end + (size & 1);
    }
    Err("no audio data in the WAV file")
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn temp(name: &str) -> PathBuf {
        std::env::temp_dir().join(format!("redline-{}-{name}.wav", std::process::id()))
    }

    #[test]
    fn round_trip_within_the_dither() {
        let path = temp("trip");
        let frames: Vec<[f32; 2]> = (0..5000).map(|i| [(i as f32 * 0.01).sin() * 0.9, -0.25]).collect();
        let mut w = WavWriter::create(&path).unwrap();
        w.write(&frames[..1234]).unwrap();
        w.write(&frames[1234..]).unwrap();
        w.finish().unwrap();
        let back = read(&path).unwrap();
        assert_eq!(std::fs::metadata(&path).unwrap().len(), 44 + 4 * 5000);
        std::fs::remove_file(&path).unwrap();
        assert_eq!((back.rate, back.channels, back.frames.len()), (RATE, 2, 5000));
        let worst = frames.iter().zip(&back.frames).flat_map(|(a, b)| [a[0] - b[0], a[1] - b[1]]);
        assert!(worst.fold(0f32, |m, d| m.max(d.abs())) < 2.6 / 32768.0);
        // Dither keeps the average exact although -0.25 falls between two steps.
        let mean = back.frames.iter().map(|f| f[1] as f64).sum::<f64>() / 5000.0;
        assert!((mean * 32768.0 / 32767.0 + 0.25).abs() < 0.03 / 32768.0 * 2.0, "{mean}");
    }

    #[test]
    fn empty_and_dropped_files_are_valid() {
        let path = temp("empty");
        WavWriter::create(&path).unwrap().finish().unwrap();
        assert!(read(&path).unwrap().frames.is_empty());
        {
            let mut w = WavWriter::create(&path).unwrap();
            w.write(&[[2.0, -2.0], [f32::NAN, 0.0]]).unwrap();
        }
        let back = read(&path).unwrap().frames;
        std::fs::remove_file(&path).unwrap();
        assert_eq!(back.len(), 2);
        assert!(back[0][0] > 0.999 && back[0][1] == -1.0, "overloads clip, never wrap");
        assert!(back[1][0].abs() < 1e-3);
    }

    #[test]
    fn rejects_rubbish() {
        assert!(parse(b"hello").is_err());
        assert!(parse(b"RIFF\0\0\0\0WAVEdata\0\0\0\0").is_err());
    }

    #[test]
    fn reads_mono_float_extensible() {
        let mut b = b"RIFF\0\0\0\0WAVEfmt ".to_vec();
        b.extend(40u32.to_le_bytes());
        b.extend(0xFFFEu16.to_le_bytes());
        b.extend(1u16.to_le_bytes());
        b.extend(44100u32.to_le_bytes());
        b.extend(176400u32.to_le_bytes());
        b.extend(4u16.to_le_bytes());
        b.extend(32u16.to_le_bytes());
        b.extend([22, 0, 32, 0, 4, 0, 0, 0, 3, 0]);
        b.extend([0; 14]);
        b.extend(b"data\xff\xff\xff\xff");
        b.extend(0.5f32.to_le_bytes());
        let w = parse(&b).unwrap();
        assert_eq!((w.rate, w.channels, w.frames), (44100, 1, vec![[0.5, 0.5]]));
    }
}
