//! Splits a page image into records, torn pages and holes, in log order.

use common::log::{self, ERASED, Error, PAGE_LEN, Record};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cause {
    Record(Error),
    /// Non-erased bytes after the last record.
    JunkTail,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Item {
    Rec(Record),
    /// Records before the bad spot are kept as `Rec` items.
    Torn {
        page: u32,
        cause: Cause,
    },
    /// Erased page with used pages after it.
    Hole {
        page: u32,
    },
}

pub struct Walk {
    pub pages: u32,
    pub items: Vec<Item>,
    /// Erased pages at the end of the image.
    pub blank_tail: u32,
}

pub fn walk(img: &[u8]) -> Result<Walk, String> {
    if !img.len().is_multiple_of(PAGE_LEN) {
        return Err(format!(
            "image length {} is not a multiple of {PAGE_LEN}",
            img.len()
        ));
    }
    let mut items = Vec::new();
    let mut erased = Vec::new();
    for (i, bytes) in img.chunks_exact(PAGE_LEN).enumerate().skip(1) {
        let page = i as u32;
        if log::is_erased(bytes) {
            erased.push(page);
            continue;
        }
        items.extend(erased.drain(..).map(|page| Item::Hole { page }));
        page_items(page, bytes, &mut items);
    }
    Ok(Walk {
        pages: (img.len() / PAGE_LEN) as u32,
        items,
        blank_tail: erased.len() as u32,
    })
}

fn page_items(page: u32, bytes: &[u8], items: &mut Vec<Item>) {
    let mut end = 0;
    for r in log::records(bytes) {
        match r {
            Ok(rec) => {
                end += rec.encoded_len();
                items.push(Item::Rec(rec));
            }
            Err(e) => {
                items.push(Item::Torn {
                    page,
                    cause: Cause::Record(e),
                });
                return;
            }
        }
    }
    if !bytes[end..].iter().all(|&b| b == ERASED) {
        items.push(Item::Torn {
            page,
            cause: Cause::JunkTail,
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use common::log::{Header, IMU_LEN, Page};

    const BLANK: [u8; PAGE_LEN] = [ERASED; PAGE_LEN];

    fn imu(seq: u32) -> Record {
        Record::Imu {
            seq,
            t_us: seq * 1000,
            gyro: [1, 2, 3],
            accel: [4, 5, 6],
        }
    }

    fn page(recs: &[Record]) -> [u8; PAGE_LEN] {
        let mut p = Page::new();
        for r in recs {
            assert!(p.push(r));
        }
        *p.bytes()
    }

    fn image(pages: &[[u8; PAGE_LEN]]) -> Vec<u8> {
        let mut img = Header::default().encode().to_vec();
        for p in pages {
            img.extend_from_slice(p);
        }
        img
    }

    #[test]
    fn clean_pages_in_order() {
        let w = walk(&image(&[page(&[imu(0), imu(1)]), page(&[imu(2)])])).unwrap();
        assert_eq!(w.pages, 3);
        assert_eq!(w.blank_tail, 0);
        assert_eq!(w.items, [imu(0), imu(1), imu(2)].map(Item::Rec).to_vec());
    }

    #[test]
    fn bad_crc_keeps_records_before_it() {
        let mut p = page(&[imu(0), imu(1), imu(2)]);
        p[IMU_LEN + 5] ^= 0x01;
        let w = walk(&image(&[p, page(&[imu(3)])])).unwrap();
        assert_eq!(
            w.items,
            [
                Item::Rec(imu(0)),
                Item::Torn {
                    page: 1,
                    cause: Cause::Record(Error::Crc)
                },
                Item::Rec(imu(3)),
            ]
        );
    }

    #[test]
    fn junk_after_records_is_torn() {
        let mut p = page(&[imu(0)]);
        p[200] = 0x00;
        let w = walk(&image(&[p])).unwrap();
        assert_eq!(
            w.items,
            [
                Item::Rec(imu(0)),
                Item::Torn {
                    page: 1,
                    cause: Cause::JunkTail
                },
            ]
        );
    }

    #[test]
    fn erased_page_between_used_is_hole() {
        let w = walk(&image(&[page(&[imu(0)]), BLANK, page(&[imu(1)])])).unwrap();
        assert_eq!(
            w.items,
            [Item::Rec(imu(0)), Item::Hole { page: 2 }, Item::Rec(imu(1))]
        );
        assert_eq!(w.blank_tail, 0);
    }

    #[test]
    fn erased_pages_at_end_are_blank_tail() {
        let w = walk(&image(&[page(&[imu(0)]), BLANK, BLANK])).unwrap();
        assert_eq!(w.items, [Item::Rec(imu(0))]);
        assert_eq!(w.blank_tail, 2);
    }

    #[test]
    fn partial_page_rejected() {
        let mut img = image(&[page(&[imu(0)])]);
        img.truncate(300);
        assert!(walk(&img).is_err());
    }
}
