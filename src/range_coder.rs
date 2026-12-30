use crate::fixedvec::FixedVec;
use core::mem::MaybeUninit;

pub const EC_SYM_BITS: u32 = 8;
pub const EC_CODE_BITS: u32 = 32;
pub const EC_SYM_MAX: u32 = (1 << EC_SYM_BITS) - 1;
pub const EC_CODE_SHIFT: u32 = EC_CODE_BITS - EC_SYM_BITS - 1;
pub const EC_CODE_TOP: u32 = 1 << (EC_CODE_BITS - 1);
pub const EC_CODE_BOT: u32 = EC_CODE_TOP >> EC_SYM_BITS;
pub const EC_CODE_EXTRA: u32 = (EC_CODE_BITS - 2) % EC_SYM_BITS + 1;
pub const BITRES: i32 = 3;

/// Exact `ceil(2^40 / d)` for `d` in `1..=256`.
/// For all `n <= u32::MAX` and `1 <= d <= 256`, `((n as u128 * RECIP_S40[d] as u128) >> 40) == n / d`.
const RECIP_S40: [u64; 257] = [
    0, 1099511627776, 549755813888, 366503875926,
    274877906944, 219902325556, 183251937963, 157073089683,
    137438953472, 122167958642, 109951162778, 99955602526,
    91625968982, 84577817522, 78536544842, 73300775186,
    68719476736, 64677154576, 61083979321, 57869033041,
    54975581389, 52357696561, 49977801263, 47804853382,
    45812984491, 43980465112, 42288908761, 40722652881,
    39268272421, 37914194062, 36650387593, 35468117026,
    34359738368, 33318534176, 32338577288, 31414617937,
    30541989661, 29716530481, 28934516521, 28192605841,
    27487790695, 26817356776, 26178848281, 25570037856,
    24988900632, 24433591729, 23902426691, 23393864421,
    22906492246, 22439012812, 21990232556, 21559051526,
    21144454381, 20745502411, 20361326441, 19991120506,
    19634136211, 19289677681, 18957097031, 18635790302,
    18325193797, 18024780784, 17734058513, 17452565521,
    17179869184, 16915563505, 16659267088, 16410621311,
    16169288644, 15934951128, 15707308969, 15486079265,
    15270994831, 15061803121, 14858265241, 14660155038,
    14467258261, 14279371790, 14096302921, 13917868707,
    13743895348, 13574217627, 13408678388, 13247128046,
    13089424141, 12935430916, 12785018928, 12638064688,
    12494450316, 12354063234, 12216795865, 12082545361,
    11951213346, 11822705676, 11696932211, 11573806609,
    11453246123, 11335171421, 11219506406, 11106178059,
    10995116278, 10886253741, 10779525763, 10674870173,
    10572227191, 10471539313, 10372751206, 10275809606,
    10180663221, 10087262641, 9995560253, 9905510161,
    9817068106, 9730191397, 9644838841, 9560970677,
    9478548516, 9397535281, 9317895151, 9239593511,
    9162596899, 9086872957, 9012390392, 8939118926,
    8867029257, 8796093023, 8726282761, 8657571873,
    8589934592, 8523345952, 8457781753, 8393218533,
    8329633544, 8267004721, 8205310656, 8144530577,
    8084644322, 8025632320, 7967475564, 7910155596,
    7853654485, 7797954807, 7743039633, 7688892502,
    7635497416, 7582838813, 7530901561, 7479670938,
    7429132621, 7379272670, 7330077519, 7281533959,
    7233629131, 7186350509, 7139685895, 7093623406,
    7048151461, 7003258776, 6958934354, 6915167471,
    6871947674, 6829264769, 6787108814, 6745470110,
    6704339194, 6663706836, 6623564023, 6583901963,
    6544712071, 6505985964, 6467715458, 6429892561,
    6392509464, 6355558543, 6319032344, 6282923588,
    6247225158, 6211930101, 6177031617, 6142523061,
    6108397933, 6074649878, 6041272681, 6008260262,
    5975606673, 5943306097, 5911352838, 5879741326,
    5848466106, 5817521841, 5786903305, 5756605382,
    5726623062, 5696951440, 5667585711, 5638521169,
    5609753203, 5581277299, 5553089030, 5525184060,
    5497558139, 5470207104, 5443126871, 5416313438,
    5389762882, 5363471356, 5337435087, 5311650376,
    5286113596, 5260821186, 5235769657, 5210955582,
    5186375603, 5162026422, 5137904803, 5114007572,
    5090331611, 5066873861, 5043631321, 5020601041,
    4997780127, 4975165737, 4952755081, 4930545417,
    4908534053, 4886718346, 4865095699, 4843663559,
    4822419421, 4801360820, 4780485339, 4759790597,
    4739274258, 4718934025, 4698767641, 4678772885,
    4658947576, 4639289569, 4619796756, 4600467062,
    4581298450, 4562288912, 4543436479, 4524739209,
    4506195196, 4487802563, 4469559463, 4451464081,
    4433514629, 4415709349, 4398046512, 4380524414,
    4363141381, 4345895762, 4328785937, 4311810306,
    4294967296,
];

/// Maximum range-coder buffer capacity. Opus packets are bounded by 1276 bytes
/// (RFC 6716 §3.1); standalone CELT usage (e.g. tests) may use up to 2048, so the
/// heap-free buffer is sized for that. The Opus encoder additionally clamps its
/// per-frame budget to `OPUS_MAX_PACKET_BYTES = 1276` (see `lib.rs`).
pub const RANGE_BUF_MAX: usize = 2048;

macro_rules! tell_frac_inline {
    ($rc:expr) => {{
        static CORRECTION: [u32; 8] = [35733, 38967, 42495, 46340, 50535, 55109, 60097, 65535];
        let nbits = $rc.nbits_total << $crate::range_coder::BITRES;
        let l = 32 - $rc.rng.leading_zeros() as i32;
        let r = $rc.rng >> (l - 16);
        let b = (r >> 12).wrapping_sub(8);

        // `rng` is above 2^23 between symbols, so `r` has 16 bits and `b` is
        // 0 to 7. The mask keeps the index inside the table for any `rng`.
        let correction = CORRECTION[(b & 7) as usize];
        let b = b + (r > correction) as u32;
        nbits - (l << 3) - b as i32
    }};
}
pub(crate) use tell_frac_inline;

#[derive(Clone)]
pub struct RangeCoder {
    pub buf: FixedVec<u8, RANGE_BUF_MAX>,
    pub storage: u32,
    pub end_offs: u32,
    pub end_window: u32,
    pub nend_bits: i32,
    pub nbits_total: i32,
    pub offs: u32,
    pub rng: u32,
    pub val: u32,
    pub ext: u32,
    pub rem: i32,
    pub error: i32,
}

/// The words of a [`RangeCoder`] without its byte buffer (44 bytes).
///
/// An encoder that codes the same symbols in two ways and keeps the better
/// result does not need a copy of the whole coder for that. The words and
/// the bytes written in between are enough: range coder bytes below `offs`
/// never change once written. `quant_coarse_energy_advanced` works this way
/// (libopus: the `ec_enc` copies in `quant_coarse_energy`).
#[derive(Clone, Copy)]
pub struct RangeCoderState {
    storage: u32,
    end_offs: u32,
    end_window: u32,
    nend_bits: i32,
    nbits_total: i32,
    offs: u32,
    rng: u32,
    val: u32,
    ext: u32,
    rem: i32,
    error: i32,
}

impl RangeCoder {
    /// Writes every field of a coder to `this`, which may be uninitialized
    /// memory: the buffer gets `bytes`, the words get `state`.
    ///
    /// Panics if `bytes.len() > RANGE_BUF_MAX`, before anything is written.
    ///
    /// # Safety
    /// `this` must be valid for writes of `Self`.
    #[inline(always)]
    unsafe fn write_parts(this: *mut Self, bytes: &[u8], state: &RangeCoderState) {
        // Every word of the state is named here. A word that is not written
        // below is reported by the compiler as an unused variable.
        let RangeCoderState {
            storage,
            end_offs,
            end_window,
            nend_bits,
            nbits_total,
            offs,
            rng,
            val,
            ext,
            rem,
            error,
        } = *state;
        // SAFETY: the caller guarantees that `this` is valid for writes. Each
        // field is written exactly once; none is read. The fields are the
        // buffer and the words of `RangeCoderState`; `save_state` fails to
        // compile when `RangeCoder` gets a field that is neither.
        unsafe {
            FixedVec::write_from_slice(&raw mut (*this).buf, bytes);
            (&raw mut (*this).storage).write(storage);
            (&raw mut (*this).end_offs).write(end_offs);
            (&raw mut (*this).end_window).write(end_window);
            (&raw mut (*this).nend_bits).write(nend_bits);
            (&raw mut (*this).nbits_total).write(nbits_total);
            (&raw mut (*this).offs).write(offs);
            (&raw mut (*this).rng).write(rng);
            (&raw mut (*this).val).write(val);
            (&raw mut (*this).ext).write(ext);
            (&raw mut (*this).rem).write(rem);
            (&raw mut (*this).error).write(error);
        }
    }

    /// Copies the words of the coder. The byte buffer is not copied.
    #[inline]
    pub fn save_state(&self) -> RangeCoderState {
        // The pattern names every field of the coder and has no `..`. A
        // field added to `RangeCoder` does not compile here until it is
        // added to `RangeCoderState` as well. `write_parts` relies on this:
        // it builds a coder from the buffer and these words alone.
        let RangeCoder {
            buf: _,
            storage,
            end_offs,
            end_window,
            nend_bits,
            nbits_total,
            offs,
            rng,
            val,
            ext,
            rem,
            error,
        } = *self;
        RangeCoderState {
            storage,
            end_offs,
            end_window,
            nend_bits,
            nbits_total,
            offs,
            rng,
            val,
            ext,
            rem,
            error,
        }
    }

    /// Puts back words saved with [`RangeCoder::save_state`].
    ///
    /// The byte buffer is not touched. Going back to an earlier state of an
    /// encoder is complete when only range coder symbols were coded since
    /// then: those write at and above the saved `offs`, and the encoder
    /// overwrites them from there. To return to a later state, the caller
    /// also puts back the bytes between the two `offs` values.
    ///
    /// Panics if the saved `storage` is larger than this coder's buffer,
    /// which means the state was saved from another coder. Such a coder
    /// could not write a valid packet: every write past the buffer would
    /// only set the error flag.
    #[inline]
    pub fn restore_state(&mut self, state: &RangeCoderState) {
        // As in `write_parts`: a word that is not put back is reported as an
        // unused variable.
        let RangeCoderState {
            storage,
            end_offs,
            end_window,
            nend_bits,
            nbits_total,
            offs,
            rng,
            val,
            ext,
            rem,
            error,
        } = *state;
        assert!(
            storage as usize <= self.buf.len(),
            "restore_state: the state belongs to a coder with a larger buffer"
        );
        self.storage = storage;
        self.end_offs = end_offs;
        self.end_window = end_window;
        self.nend_bits = nend_bits;
        self.nbits_total = nbits_total;
        self.offs = offs;
        self.rng = rng;
        self.val = val;
        self.ext = ext;
        self.rem = rem;
        self.error = error;
    }

    pub fn new_encoder(size: u32) -> Self {
        let size = (size as usize).clamp(1, RANGE_BUF_MAX);
        let buf = FixedVec::from_value(0u8, size);
        RangeCoder {
            buf,
            storage: size as u32,
            end_offs: 0,
            end_window: 0,
            nend_bits: 0,
            nbits_total: 33,
            offs: 0,
            rng: 1 << 31,
            val: 0,
            ext: 0,
            rem: -1,
            error: 0,
        }
    }

    #[inline]
    pub fn reset_for_encode(&mut self, size: u32) {
        let size = (size as usize).clamp(1, RANGE_BUF_MAX);
        self.buf.resize(size, 0);
        self.storage = size as u32;
        self.end_offs = 0;
        self.end_window = 0;
        self.nend_bits = 0;
        self.nbits_total = 33;
        self.offs = 0;
        self.rng = 1 << 31;
        self.val = 0;
        self.ext = 0;
        self.rem = -1;
        self.error = 0;
    }

    /// Starts decoding `data`. At most `RANGE_BUF_MAX` bytes are used.
    ///
    /// The coder keeps its own copy of the packet. Only the packet bytes are
    /// copied: the coder is built in the caller's variable (see
    /// `init_decoder`), not in a local that is then moved.
    #[inline]
    pub fn new_decoder(data: &[u8]) -> Self {
        let mut rc = MaybeUninit::<Self>::uninit();
        // SAFETY: `rc` is valid for writes. `init_decoder` writes every field.
        unsafe {
            Self::init_decoder(rc.as_mut_ptr(), data);
            rc.assume_init()
        }
    }

    /// Writes a decoder for `data` to `this`.
    ///
    /// This is a separate call on purpose. A function that builds the coder
    /// in a local and returns it copies all 2104 bytes to the caller (twice,
    /// before this function existed), however short the packet is. A call
    /// that fills memory through a pointer, followed by one move of the
    /// result, is a pattern the compiler turns into "fill the caller's
    /// variable directly".
    ///
    /// # Safety
    /// `this` must be valid for writes of `Self`.
    #[inline(never)]
    unsafe fn init_decoder(this: *mut Self, data: &[u8]) {
        let n = data.len().min(RANGE_BUF_MAX);
        let start = RangeCoderState {
            storage: n as u32,
            end_offs: 0,
            end_window: 0,
            nend_bits: 0,
            nbits_total: (EC_CODE_BITS + 1
                - ((EC_CODE_BITS - EC_CODE_EXTRA) / EC_SYM_BITS) * EC_SYM_BITS)
                as i32,
            offs: 0,
            rng: 1 << EC_CODE_EXTRA,
            val: 0,
            ext: 0,
            rem: 0,
            error: 0,
        };
        // SAFETY: the caller guarantees that `this` is valid for writes.
        // `write_parts` writes every field (it cannot panic here, because
        // `n <= RANGE_BUF_MAX`), so the reference made afterwards points to
        // an initialized coder.
        let rc = unsafe {
            Self::write_parts(this, &data[..n], &start);
            &mut *this
        };

        rc.rem = rc.read_byte() as i32;
        rc.val = rc
            .rng
            .wrapping_sub(1)
            .wrapping_sub(rc.rem as u32 >> (EC_SYM_BITS - EC_CODE_EXTRA));

        rc.normalize_decoder();
    }

    #[inline(always)]
    fn normalize_decoder(&mut self) {
        let mut guard = 0u32;
        while self.rng <= EC_CODE_BOT {
            guard += 1;
            if guard > 100 {
                self.error = 1;
                self.rng = EC_CODE_BOT + 1;
                break;
            }
            self.nbits_total += EC_SYM_BITS as i32;
            self.rng <<= EC_SYM_BITS;

            let sym = self.rem;
            self.rem = self.read_byte() as i32;

            let combined_sym = ((sym << EC_SYM_BITS) | self.rem) >> (EC_SYM_BITS - EC_CODE_EXTRA);
            self.val = (self.val << EC_SYM_BITS).wrapping_add(EC_SYM_MAX & !combined_sym as u32)
                & (EC_CODE_TOP - 1);
        }
    }

    fn read_byte(&mut self) -> u8 {
        if self.offs < self.storage {
            let b = self.buf[self.offs as usize];
            self.offs += 1;
            b
        } else {
            0
        }
    }

    #[inline(always)]
    pub fn enc_uint(&mut self, fl: u32, ft: u32) {
        if ft > 1 {
            let ft_minus_1 = ft - 1;
            let ftb = 32 - ft_minus_1.leading_zeros() as i32;
            if ftb > 8 {
                let s = ftb - 8;
                let fl_low = fl & ((1u32 << s) - 1);
                let fl = fl >> s;
                let ft = (ft_minus_1 >> s) + 1;
                self.encode(fl, fl.wrapping_add(1), ft);
                self.enc_bits(fl_low, s as u32);
            } else {
                self.encode(fl, fl.wrapping_add(1), ft);
            }
        }
    }

    /// Decodes an integer from 0 to `ft - 1` (libopus: `ec_dec_uint`,
    /// celt/entdec.c).
    ///
    /// Above 256 values the integer is coded in two parts: the high bits
    /// with the range coder, the low bits as raw bits. In a damaged packet
    /// the two parts can combine to `ft` or more. As in libopus, the result
    /// is then `ft - 1` and the error flag of the coder is set.
    #[inline(always)]
    pub fn dec_uint(&mut self, ft: u32) -> u32 {
        if ft > 1 {
            let ft_minus_1 = ft - 1;
            let ftb = 32 - ft_minus_1.leading_zeros() as i32;
            if ftb > 8 {
                let s = ftb - 8;
                let ft = (ft_minus_1 >> s) + 1;
                let fs = self.decode(ft);
                self.update(fs, fs.wrapping_add(1), ft);
                let t = (fs << s) | self.dec_bits(s as u32);
                if t <= ft_minus_1 {
                    t
                } else {
                    self.error = 1;
                    ft_minus_1
                }
            } else {
                let fs = self.decode(ft);
                self.update(fs, fs.wrapping_add(1), ft);
                fs
            }
        } else {
            0
        }
    }

    #[inline(always)]
    pub fn enc_bits(&mut self, val: u32, bits: u32) {
        if bits == 0 {
            return;
        }
        let mut window = self.end_window;
        let mut used = self.nend_bits;
        if (used as u32) + bits > EC_CODE_BITS {
            while used >= EC_SYM_BITS as i32 {
                self.write_byte_at_end((window & EC_SYM_MAX) as u8);
                window >>= EC_SYM_BITS;
                used -= EC_SYM_BITS as i32;
            }
        }
        window |= (val & ((1 << bits) - 1)) << used;
        used += bits as i32;
        self.end_window = window;
        self.nend_bits = used;
        self.nbits_total += bits as i32;
    }

    pub fn dec_bits(&mut self, bits: u32) -> u32 {
        if bits == 0 {
            return 0;
        }
        let mut window = self.end_window;
        let mut used = self.nend_bits;
        if used < bits as i32 {
            loop {
                let byte = if self.end_offs < self.storage {
                    self.end_offs += 1;
                    self.buf[(self.storage - self.end_offs) as usize]
                } else {
                    0
                };
                window |= (byte as u32) << used;
                used += 8;
                if used > 32 - 8 {
                    break;
                }
            }
        }
        let ret = window & ((1 << bits) - 1);
        self.end_window = window >> bits;
        self.nend_bits = used - bits as i32;
        self.nbits_total += bits as i32;
        ret
    }

    #[inline(always)]
    pub fn tell_frac(&self) -> i32 {
        static CORRECTION: [u32; 8] = [35733, 38967, 42495, 46340, 50535, 55109, 60097, 65535];
        let nbits = self.nbits_total << BITRES;
        let l = 32 - self.rng.leading_zeros() as i32;
        let r = self.rng >> (l - 16);
        let b = (r >> 12).wrapping_sub(8);
        let b = b + (r > CORRECTION[b as usize]) as u32;
        nbits - (l << 3) - b as i32
    }

    /// Integer bit count matching C's `ec_tell()`: `nbits_total - EC_ILOG(rng)`.
    #[inline(always)]
    pub fn tell(&self) -> i32 {
        self.nbits_total - (32 - self.rng.leading_zeros() as i32)
    }

    #[inline(always)]
    pub fn tell_fast(&self) -> i32 {
        self.nbits_total
    }

    /// Shrink the range coder buffer, moving end-coded bytes to the new end.
    /// Equivalent to C's `ec_enc_shrink`.
    pub fn shrink(&mut self, new_size: u32) {
        debug_assert!(self.offs + self.end_offs <= new_size);
        if self.end_offs > 0 {
            let old_end_start = (self.storage - self.end_offs) as usize;
            let old_end_end = self.storage as usize;
            let new_end_start = (new_size - self.end_offs) as usize;
            self.buf
                .copy_within(old_end_start..old_end_end, new_end_start);
        }
        self.storage = new_size;
    }

    /// Writes the next range coder byte, or sets the error flag when the
    /// buffer is full (libopus: `ec_write_byte`).
    ///
    /// The second condition is always true for a coder whose `storage` is
    /// within its buffer. It is what keeps the write inside the buffer when
    /// safe code has set `storage`, `offs` or the buffer length to something
    /// else: all three are public.
    #[inline(always)]
    fn write_byte(&mut self, value: u8) {
        let offs = self.offs as usize;
        if self.offs + self.end_offs < self.storage && offs < self.buf.len() {
            self.buf[offs] = value;
            self.offs += 1;
        } else {
            self.error = 1;
        }
    }

    #[inline(always)]
    fn carry_out(&mut self, c: i32) {
        if c != EC_SYM_MAX as i32 {
            let carry = c >> EC_SYM_BITS;
            if self.rem >= 0 {
                self.write_byte((self.rem + carry) as u8);
            }
            if self.ext > 0 {
                let sym = (EC_SYM_MAX as i32 + carry) & EC_SYM_MAX as i32;

                let ext = self.ext as usize;
                for _j in 0..ext {
                    self.write_byte(sym as u8);
                }
                self.ext = 0;
            }
            self.rem = c & EC_SYM_MAX as i32;
        } else {
            self.ext += 1;
        }
    }

    #[inline(always)]
    fn celt_udiv(n: u32, d: u32) -> u32 {
        // assert! (not debug_assert!): d == 0 is a hard arithmetic fault in
        // release builds too. Fail fast with a clear message instead.
        assert!(d > 0, "celt_udiv: division by zero");
        if (d as usize) < RECIP_S40.len() {
            // Exact multiply-high reciprocal for every `n <= u32::MAX` and `d in 1..=256`.
            (((n as u128) * (RECIP_S40[d as usize] as u128)) >> 40) as u32
        } else {
            n / d
        }
    }

    #[inline(always)]
    pub fn encode(&mut self, fl: u32, fh: u32, ft: u32) {
        // assert! (not debug_assert!): ft == 0 hits celt_udiv's hard fault in
        // release as well.
        assert!(ft > 0, "encode: ft must be > 0");
        let r = Self::celt_udiv(self.rng, ft);
        if fl > 0 {
            self.val = self
                .val
                .wrapping_add(self.rng.wrapping_sub(r.wrapping_mul(ft.wrapping_sub(fl))));
            self.rng = r.wrapping_mul(fh.wrapping_sub(fl));
        } else {
            self.rng = self.rng.wrapping_sub(r.wrapping_mul(ft.wrapping_sub(fh)));
        }
        self.normalize_encoder();
    }

    #[inline(always)]
    fn normalize_encoder(&mut self) {
        while self.rng <= EC_CODE_BOT {
            let c = (self.val >> EC_CODE_SHIFT) as i32;
            if c != EC_SYM_MAX as i32 {
                let carry = c >> EC_SYM_BITS;
                if self.rem >= 0 {
                    self.write_byte((self.rem + carry) as u8);
                }
                if self.ext > 0 {
                    let sym = (EC_SYM_MAX as i32 + carry) & EC_SYM_MAX as i32;
                    let ext = self.ext as usize;
                    for _j in 0..ext {
                        self.write_byte(sym as u8);
                    }
                    self.ext = 0;
                }
                self.rem = c & EC_SYM_MAX as i32;
            } else {
                self.ext += 1;
            }
            self.val = (self.val << EC_SYM_BITS) & (EC_CODE_TOP - 1);
            self.rng <<= EC_SYM_BITS;
            self.nbits_total = self.nbits_total.wrapping_add(EC_SYM_BITS as i32);
        }
    }

    #[inline(always)]
    pub fn encode_bit_logp(&mut self, val: bool, logp: u32) {
        let s = self.rng >> logp;
        let r = self.rng.wrapping_sub(s);
        if val {
            self.val = self.val.wrapping_add(r);
            self.rng = s;
        } else {
            self.rng = r;
        }
        self.normalize_encoder();
    }

    #[inline(always)]
    pub fn encode_icdf(&mut self, s: i32, icdf: &[u8], ftb: u32) {
        // The table is indexed with a check: a symbol outside the table is
        // a bug in the caller and panics, it does not read other memory. A
        // negative symbol becomes a huge index. Entry `s` is read first, so
        // that one check covers entry `s - 1` as well.
        let s = s as usize;
        let lower = icdf[s] as u32;
        let r = self.rng >> ftb;
        if s > 0 {
            let val = icdf[s - 1] as u32;
            self.val = self
                .val
                .wrapping_add(self.rng.wrapping_sub(r.wrapping_mul(val)));
            self.rng = r.wrapping_mul(val.wrapping_sub(lower));
        } else {
            self.rng = self.rng.wrapping_sub(r.wrapping_mul(lower));
        }
        self.normalize_encoder();
    }

    #[inline(always)]
    pub fn decode_bit_logp(&mut self, logp: u32) -> bool {
        let s = self.rng >> logp;
        let ret = self.val < s;
        if !ret {
            self.val = self.val.wrapping_sub(s);
            self.rng = self.rng.wrapping_sub(s);
        } else {
            self.rng = s;
        }
        self.normalize_decoder();
        ret
    }

    #[inline(always)]
    pub fn decode_icdf(&mut self, icdf: &[u8], ftb: u32) -> i32 {
        let mut s = self.rng;
        let d = self.val;
        let r = s >> ftb;
        let mut ret = 0;
        let mut t;

        loop {
            t = s;
            s = r.wrapping_mul(icdf[ret] as u32);
            ret += 1;
            if d >= s {
                break;
            }
        }

        self.val = d.wrapping_sub(s);
        self.rng = t.wrapping_sub(s);
        self.normalize_decoder();
        (ret - 1) as i32
    }

    #[inline(always)]
    pub fn decode(&mut self, ft: u32) -> u32 {
        assert!(ft > 0, "decode: ft must be > 0");
        let r = Self::celt_udiv(self.rng, ft);
        self.ext = r;
        let s = self.val / r;
        ft - ft.min(s.wrapping_add(1))
    }

    #[inline(always)]
    pub fn update(&mut self, fl: u32, fh: u32, ft: u32) {
        let s = self.ext.wrapping_mul(ft.wrapping_sub(fh));
        self.val = self.val.wrapping_sub(s);
        self.rng = if fl > 0 {
            self.ext.wrapping_mul(fh.wrapping_sub(fl))
        } else {
            self.rng.wrapping_sub(s)
        };
        self.normalize_decoder();
    }

    pub fn laplace_encode(&mut self, value: &mut i32, fs: u32, decay: i32) {
        let mut val = *value;
        let mut fl = 0;
        let mut fs_val = fs;

        if val != 0 {
            let s = if val < 0 { -1 } else { 0 };
            val = (val + s) ^ s;
            fl = fs_val;
            fs_val = self.laplace_get_freq1(fs_val, decay);

            let mut i = 1;
            while fs_val > 0 && i < val {
                fs_val *= 2;
                fl += fs_val + 2;
                fs_val = ((fs_val as i32 * decay) >> 15) as u32;
                i += 1;
            }

            if fs_val == 0 {
                let ndi_max = 32768 - fl + 1 - 1;
                let ndi_max = (ndi_max as i32 - s) >> 1;
                let di = (val - i).min(ndi_max - 1);
                fl += (2 * di + 1 + s) as u32;
                fs_val = 1u32.min(32768 - fl);
                *value = (i + di + s) ^ s;
            } else {
                fs_val += 1;
                fl += fs_val & (!s as u32);
            }
        }
        self.encode(fl, fl.wrapping_add(fs_val), 1 << 15);
    }

    fn laplace_get_freq1(&self, fs0: u32, decay: i32) -> u32 {
        let ft = 32768 - (2 * 16) - fs0;
        ((ft as i32 * (16384 - decay)) >> 15) as u32
    }

    /// `#[inline]`: the coarse energy decoder calls this once per band and
    /// channel from another module. Without the attribute the default
    /// release build (16 code-generation units) inlines it in some builds
    /// and not in others, depending on how the crate happens to be split,
    /// and the 2.5 ms decode rows move by 1 to 2 % with it.
    ///
    /// `laplace_encode` is left without the attribute on purpose: inlined
    /// into the coarse energy encoder it measured 12 to 19 % slower there.
    #[inline]
    pub fn laplace_decode(&mut self, fs: u32, decay: i32) -> i32 {
        let fm = self.decode(1 << 15);
        let mut fl = 0;
        let mut fs_val = fs;
        let mut val = 0;

        if fm >= fs_val {
            val += 1;
            fl = fs_val;
            fs_val = self.laplace_get_freq1(fs_val, decay) + 1;

            while fs_val > 1 && fm >= fl + 2 * fs_val {
                fs_val *= 2;
                fl += fs_val;
                fs_val = (((fs_val as i32 - 2) * decay) >> 15) as u32 + 1;
                val += 1;
            }

            if fs_val <= 1 {
                let di = (fm - fl) >> 1;
                val += di as i32;
                fl += 2 * di;
            }

            if fm < fl + fs_val {
                val = -val;
            } else {
                fl += fs_val;
            }
        }

        self.update(fl, fl.wrapping_add(fs_val.min(32768 - fl)), 1 << 15);
        val
    }

    /// libopus `ec_dec_icdf16` (celt/entdec.c): `decode_icdf` with a table
    /// of 16-bit values. The table must end with 0.
    #[cfg(feature = "dred")]
    pub fn decode_icdf16(&mut self, icdf: &[u16], ftb: u32) -> i32 {
        let mut s = self.rng;
        let d = self.val;
        let r = s >> ftb;
        let mut ret = 0;
        let mut t;
        loop {
            t = s;
            s = r.wrapping_mul(icdf[ret] as u32);
            ret += 1;
            if d >= s {
                break;
            }
        }
        self.val = d.wrapping_sub(s);
        self.rng = t.wrapping_sub(s);
        self.normalize_decoder();
        (ret - 1) as i32
    }

    /// libopus `ec_laplace_decode_p0` (celt/laplace.c), the Laplace code of
    /// DRED: the probability `p0` of zero and the `decay` of the larger
    /// magnitudes, both in Q15. The magnitude is coded in steps of up to 7.
    #[cfg(feature = "dred")]
    pub fn laplace_decode_p0(&mut self, p0: u16, decay: u16) -> i32 {
        let first = 32768 - p0;
        let sign_icdf = [first, first / 2, 0];
        let mut s = self.decode_icdf16(&sign_icdf, 15);
        if s == 2 {
            s = -1;
        }
        if s == 0 {
            return 0;
        }
        let decay = decay as i32;
        let mut icdf = [0u16; 8];
        icdf[0] = 7.max(decay) as u16;
        for i in 1..7 {
            icdf[i] = (7 - i as i32).max((icdf[i - 1] as i32 * decay) >> 15) as u16;
        }
        let mut value = 1i32;
        loop {
            let v = self.decode_icdf16(&icdf, 15);
            value = value.wrapping_add(v);
            if v != 7 {
                break;
            }
        }
        s * value
    }

    /// libopus `ec_enc_icdf16` (celt/entenc.c): `encode_icdf` with a table
    /// of 16-bit values. The table must end with 0.
    #[cfg(feature = "dred")]
    pub fn encode_icdf16(&mut self, s: usize, icdf: &[u16], ftb: u32) {
        let lower = icdf[s] as u32;
        let r = self.rng >> ftb;
        if s > 0 {
            let val = icdf[s - 1] as u32;
            self.val = self.val.wrapping_add(self.rng.wrapping_sub(r.wrapping_mul(val)));
            self.rng = r.wrapping_mul(val.wrapping_sub(lower));
        } else {
            self.rng = self.rng.wrapping_sub(r.wrapping_mul(lower));
        }
        self.normalize_encoder();
    }

    /// libopus `ec_laplace_encode_p0` (celt/laplace.c): writes `value` with
    /// the Laplace code that `laplace_decode_p0` reads. First the sign
    /// (zero, positive or negative), then the magnitude less one in steps
    /// of up to 7.
    #[cfg(feature = "dred")]
    pub fn laplace_encode_p0(&mut self, value: i32, p0: u16, decay: u16) {
        let first = 32768 - p0;
        let sign_icdf = [first, first / 2, 0];
        let s = if value == 0 { 0 } else if value > 0 { 1 } else { 2 };
        self.encode_icdf16(s, &sign_icdf, 15);
        let mut value = value.unsigned_abs() as i32;
        if value != 0 {
            let decay = decay as i32;
            let mut icdf = [0u16; 8];
            icdf[0] = 7.max(decay) as u16;
            for i in 1..7 {
                icdf[i] = (7 - i as i32).max((icdf[i - 1] as i32 * decay) >> 15) as u16;
            }
            value -= 1;
            loop {
                self.encode_icdf16(value.min(7) as usize, &icdf, 15);
                value -= 7;
                if value < 0 {
                    break;
                }
            }
        }
    }

    /// Writes the next byte of raw bits, from the end of the buffer
    /// downwards, or sets the error flag when the buffer is full (libopus:
    /// `ec_write_byte_at_end`). As in `write_byte`, the second condition
    /// only matters for a coder whose public words were set inconsistently.
    #[inline(always)]
    fn write_byte_at_end(&mut self, value: u8) {
        let idx = self.storage.wrapping_sub(self.end_offs).wrapping_sub(1) as usize;
        if self.offs + self.end_offs < self.storage && idx < self.buf.len() {
            self.end_offs += 1;
            self.buf[idx] = value;
        } else {
            self.error = 1;
        }
    }

    pub fn patch_initial_bits(&mut self, val: u32, nbits: u32) {
        let shift = EC_SYM_BITS - nbits;
        let mask = ((1u32 << nbits) - 1) << shift;
        if self.offs > 0 {
            self.buf[0] = ((self.buf[0] as u32 & !mask) | (val << shift)) as u8;
        } else if self.rem >= 0 {
            self.rem = ((self.rem as u32 & !mask) | (val << shift)) as i32;
        } else if self.rng <= (EC_CODE_TOP >> nbits) {
            let mask_shifted = mask << EC_CODE_SHIFT;
            self.val = (self.val & !mask_shifted) | (val << (EC_CODE_SHIFT + shift));
        } else {
            self.error = -1;
        }
    }

    pub fn done(&mut self) {
        let ilog = 32 - self.rng.leading_zeros();
        let mut l = (EC_CODE_BITS - ilog) as i32;
        let mut msk = (EC_CODE_TOP - 1) >> l;
        let mut end = (self.val.wrapping_add(msk)) & !msk;

        if (end | msk) >= self.val.wrapping_add(self.rng) {
            l += 1;
            msk >>= 1;
            end = (self.val.wrapping_add(msk)) & !msk;
        }

        while l > 0 {
            self.carry_out((end >> EC_CODE_SHIFT) as i32);
            end = (end << EC_SYM_BITS) & (EC_CODE_TOP - 1);
            l -= EC_SYM_BITS as i32;
        }

        if self.rem >= 0 || self.ext > 0 {
            self.carry_out(0);
        }

        let mut window = self.end_window;
        let mut used = self.nend_bits;
        while used >= EC_SYM_BITS as i32 {
            self.write_byte_at_end((window & EC_SYM_MAX) as u8);
            window >>= EC_SYM_BITS;
            used -= EC_SYM_BITS as i32;
        }

        if self.error == 0 {
            // Clear the unused bytes between the range coder bytes and the
            // raw bits. One slice fill instead of a store per byte: the gap
            // is about 1.2 kB in a SILK frame coded into a 1275-byte buffer.
            let gap_start = self.offs as usize;
            let gap_end = (self.storage - self.end_offs) as usize;
            if gap_start < gap_end {
                self.buf[gap_start..gap_end].fill(0);
            }

            if used > 0 {
                if self.end_offs >= self.storage {
                    self.error = -1;
                } else {
                    // If we've busted, don't add too many extra bits to the
                    // last byte; it would corrupt the range coder data.
                    if self.offs + self.end_offs >= self.storage && -l < used {
                        window &= (1u32 << (-l as u32)) - 1;
                        self.error = -1;
                    }
                    let idx = (self.storage - self.end_offs - 1) as usize;
                    self.buf[idx] |= window as u8;
                }
            }
        }
    }

    /// Flush pending output and return the encoded bytes.
    ///
    /// Allocates and is therefore only available with the `std` feature. The
    /// `#![no_std]` encoder path reads `self.buf[..self.offs]` directly instead.
    #[cfg(feature = "std")]
    pub fn finish(&mut self) -> Vec<u8> {
        self.done();

        let extra_end = if self.nend_bits > 0 && self.end_offs == 0 {
            1
        } else {
            0
        };
        let mut result = Vec::with_capacity((self.offs + self.end_offs + extra_end) as usize);
        result.extend_from_slice(&self.buf[0..self.offs as usize]);
        if extra_end > 0 {
            result.push(self.buf[(self.storage - 1) as usize]);
        }
        result.extend_from_slice(
            &self.buf[(self.storage - self.end_offs) as usize..self.storage as usize],
        );
        result
    }
}

#[cfg(all(test, feature = "std"))]
mod tests {
    use super::*;

    /// Small deterministic pseudo-random generator.
    struct Lcg(u64);
    impl Lcg {
        fn next(&mut self) -> u32 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (self.0 >> 32) as u32
        }
    }

    /// `tell_frac_inline!` gives the value of `tell_frac` for every range a
    /// coder can have between two symbols (above 2^23).
    #[test]
    fn tell_frac_inline_matches_tell_frac() {
        let mut rng = Lcg(5);
        let mut rc = RangeCoder::new_encoder(64);
        let mut ranges: Vec<u32> = vec![(1 << 23) + 1, (1 << 24) - 1, 1 << 24, 1 << 31, u32::MAX];
        for shift in 0..8 {
            // Around each threshold of the correction table.
            for c in [35733u32, 38967, 42495, 46340, 50535, 55109, 60097, 65535] {
                for d in [0u32, 1] {
                    ranges.push(((c + d) << 8 >> shift).max((1 << 23) + 1));
                }
            }
        }
        for _ in 0..20_000 {
            ranges.push(rng.next().max((1 << 23) + 1));
        }
        for rng_value in ranges {
            rc.rng = rng_value;
            rc.nbits_total = 33 + (rng.next() % 10_000) as i32;
            let inline = tell_frac_inline!(rc);
            assert_eq!(inline, rc.tell_frac(), "rng {rng_value:#x}");
        }
    }

    /// A range that no coder has between symbols (zero, or below 2^15) must
    /// not make `tell_frac_inline!` read outside its table. The value itself
    /// has no meaning; release builds must return and debug builds may panic
    /// on the shift.
    #[test]
    fn tell_frac_inline_stays_inside_its_table_for_any_range() {
        let mut rc = RangeCoder::new_encoder(64);
        for rng_value in [0u32, 1, 255, 1 << 15, (1 << 16) - 1, 1 << 16, 1 << 22] {
            rc.rng = rng_value;
            let result = std::panic::catch_unwind(|| {
                let rc = rc.clone();
                tell_frac_inline!(rc)
            });
            if cfg!(not(debug_assertions)) {
                assert!(result.is_ok(), "rng {rng_value:#x}");
            }
        }
    }

    #[test]
    fn test_laplace() {
        let mut enc = RangeCoder::new_encoder(100);
        let mut val = -3;
        let fs = 100 << 7;
        let decay = 120 << 6;
        enc.laplace_encode(&mut val, fs, decay);
        enc.done();

        assert_eq!(enc.offs, 1);
        assert_eq!(enc.buf[0], 224);

        let mut dec = RangeCoder::new_decoder(&enc.buf[..enc.offs as usize]);
        let decoded_val = dec.laplace_decode(fs, decay);
        assert_eq!(decoded_val, -3);
    }

    #[test]
    fn test_icdf_consistency() {
        let mut enc = RangeCoder::new_encoder(1024);
        let icdf = [2, 1, 0];
        enc.encode_icdf(0, &icdf, 2);
        enc.encode_icdf(1, &icdf, 2);
        enc.encode_icdf(2, &icdf, 2);
        enc.done();
        let data = enc.buf[..enc.offs as usize].to_vec();

        let mut dec = RangeCoder::new_decoder(&data);
        let s0 = dec.decode_icdf(&icdf, 2);
        let s1 = dec.decode_icdf(&icdf, 2);
        let s2 = dec.decode_icdf(&icdf, 2);

        assert_eq!(s0, 0);
        assert_eq!(s1, 1);
        assert_eq!(s2, 2);
    }

    #[test]
    fn test_icdf_last_symbol_no_oob() {
        let icdf: &[u8] = &[170, 85, 0];
        let ftb = 8u32;

        for sym in 0..3i32 {
            let mut enc = RangeCoder::new_encoder(256);
            enc.encode_icdf(sym, icdf, ftb);
            enc.done();
            let data = enc.buf[..enc.offs as usize].to_vec();

            let mut dec = RangeCoder::new_decoder(&data);
            let decoded = dec.decode_icdf(icdf, ftb);
            assert_eq!(decoded, sym, "往返失败: 编码 symbol={sym} 解码得 {decoded}");
        }
    }

    #[test]
    fn test_icdf_decode_terminates() {
        let icdf: &[u8] = &[192, 128, 64, 0];
        let ftb = 8u32;

        let symbols = [0i32, 1, 2, 3];
        let mut enc = RangeCoder::new_encoder(256);
        for &s in &symbols {
            enc.encode_icdf(s, icdf, ftb);
        }
        enc.done();
        let data = enc.buf[..enc.offs as usize].to_vec();

        let mut dec = RangeCoder::new_decoder(&data);
        for &expected in &symbols {
            let got = dec.decode_icdf(icdf, ftb);
            assert_eq!(got, expected, "解码器输出 {got}，期望 {expected}");
        }
    }

    #[test]
    fn test_bits_only() {
        let mut enc = RangeCoder::new_encoder(1024);

        enc.enc_bits(1, 1);
        enc.enc_bits(5, 3);
        enc.enc_bits(7, 3);
        enc.enc_bits(0, 2);

        let data = enc.finish();
        let mut dec = RangeCoder::new_decoder(&data);

        let b1 = dec.dec_bits(1);
        let b2 = dec.dec_bits(3);
        let b3 = dec.dec_bits(3);
        let b4 = dec.dec_bits(2);

        assert_eq!(b1, 1);
        assert_eq!(b2, 5);
        assert_eq!(b3, 7);
        assert_eq!(b4, 0);
    }

    #[test]
    fn test_interleaved_bits_entropy() {
        let mut enc = RangeCoder::new_encoder(1024);

        enc.enc_bits(1, 1);

        enc.encode(10, 20, 100);

        enc.enc_bits(5, 3);

        enc.encode(50, 60, 100);

        let data = enc.finish();

        let mut dec = RangeCoder::new_decoder(&data);

        let b1 = dec.dec_bits(1);
        let d1 = dec.decode(100);
        dec.update(10, 20, 100);
        let b2 = dec.dec_bits(3);
        let d2 = dec.decode(100);
        dec.update(50, 60, 100);

        assert_eq!(b1, 1);
        assert!((10..20).contains(&d1), "d1={} expected in [10, 20)", d1);
        assert_eq!(b2, 5);
        assert!((50..60).contains(&d2), "d2={} expected in [50, 60)", d2);
    }

    /// Values written with `laplace_encode_p0` read back with
    /// `laplace_decode_p0`, for every table that DRED codes with: `p0` and
    /// `decay` are 8-bit values shifted left by 7, and `p0` is 1 to 254.
    /// (With `p0` 0 a zero has no probability: the coder could stop
    /// moving, in libopus too. DRED's tables have no such entry for a
    /// value it codes.)
    #[cfg(feature = "dred")]
    #[test]
    fn laplace_p0_values_read_back() {
        let mut rng = Lcg(7);
        for _ in 0..200 {
            let p0 = ((1 + rng.next() % 254) as u16) << 7;
            let decay = ((rng.next() % 256) as u16) << 7;
            let values: Vec<i32> = (0..50)
                .map(|_| match rng.next() % 4 {
                    0 => 0,
                    1 => (rng.next() % 5) as i32 - 2,
                    2 => (rng.next() % 41) as i32 - 20,
                    _ => (rng.next() % 401) as i32 - 200,
                })
                .collect();
            let mut enc = RangeCoder::new_encoder(1000);
            for &v in &values {
                enc.laplace_encode_p0(v, p0, decay);
            }
            enc.done();
            assert_eq!(enc.error, 0);
            let mut dec = RangeCoder::new_decoder(&enc.buf[..enc.storage as usize]);
            for &v in &values {
                assert_eq!(dec.laplace_decode_p0(p0, decay), v, "p0 {p0} decay {decay}");
            }
        }
    }
}
