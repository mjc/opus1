//! Multistream decoder: a port of libopus 1.6 `opus_multistream_decoder.c`.
//!
//! A multistream packet holds one ordinary Opus packet per stream. Every
//! stream has its own [`OpusDecoder`] with 1 or 2 channels. This decoder
//! decodes the streams one after the other and copies each decoded channel
//! to the output channels that the [`ChannelLayout`] names.
//!
//! Memory is allocated in the constructor only. Decoding allocates nothing.

#[cfg(not(feature = "std"))]
use alloc::{vec, vec::Vec};
use crate::Error;
use super::layout::{ChannelLayout, ChannelsByEntry, SILENT_CHANNEL};
use super::{ChannelMappingTable, ChannelSink, Sample};
use crate::{Bandwidth, Channels, OpusDecoder, SampleRate, packet};

/// Decoder for a multistream Opus stream: libopus `OpusMSDecoder`.
///
/// Samples are interleaved: sample `i` of output channel `c` is at index
/// `i * channels + c`. A frame size is always in samples per channel.
pub struct MultistreamDecoder {
    layout: ChannelLayout,
    /// The output channels of each decoded channel, and the silent ones.
    outputs: ChannelsByEntry,
    sampling_rate: SampleRate,
    /// One decoder per stream. The first `layout.coupled_streams()` of them
    /// have 2 channels, the others 1.
    decoders: Vec<OpusDecoder>,
    /// Output of one stream: room for 120 ms of stereo, the longest packet.
    buf: Vec<f32>,
}

impl core::fmt::Debug for MultistreamDecoder {
    /// The layout and the main settings, as their getters return them. The
    /// stream decoders and the buffer are left out.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("MultistreamDecoder")
            .field("sampling_rate", &self.sampling_rate)
            .field("layout", &self.layout)
            .field("complexity", &self.complexity())
            .field("gain", &self.gain())
            .field("phase_inversion_disabled", &self.phase_inversion_disabled())
            .finish_non_exhaustive()
    }
}

/// Interleaved output: libopus `opus_copy_channel_out_float` and
/// `opus_copy_channel_out_short`. 16-bit samples are rounded and limited to
/// the 16-bit range.
struct InterleavedSink<'a, T> {
    out: &'a mut [T],
    channels: usize,
}

impl<T: Sample> ChannelSink for InterleavedSink<'_, T> {
    #[inline]
    fn put(&mut self, dst_channel: usize, src: Option<(&[f32], usize, usize)>, frame_size: usize) {
        let channels = self.channels.max(1);
        if dst_channel >= channels {
            return;
        }
        // Row `i` of the output holds sample `i` of every channel, and so
        // does row `i` of the stream's samples. The decoder checked that
        // `out` has `frame_size` whole rows. Both sides of the `zip` below
        // are whole rows, and both channel indices are checked before the
        // loop, so the loop runs on one counter, without index checks.
        let len = frame_size.saturating_mul(channels).min(self.out.len());
        let rows = self.out[..len].chunks_exact_mut(channels);
        match src {
            Some((samples, stride, channel)) => {
                let stride = stride.max(1);
                if channel >= stride {
                    return;
                }
                for (row, frame) in rows.zip(samples.chunks_exact(stride)) {
                    row[dst_channel] = T::from_f32(frame[channel]);
                }
            }
            None => {
                for row in rows {
                    row[dst_channel] = T::ZERO;
                }
            }
        }
    }
}

impl MultistreamDecoder {
    /// Creates a decoder for a layout given as numbers: libopus
    /// `opus_multistream_decoder_create`.
    ///
    /// - `sampling_rate`: output rate.
    /// - `channels`: number of output channels, 1 to 255.
    /// - `streams`: number of streams in a packet, at least 1.
    /// - `coupled_streams`: how many of the streams are stereo. They are the
    ///   first streams of a packet. `streams + coupled_streams` is at most
    ///   255.
    /// - `mapping`: one entry per output channel, see [`ChannelLayout`]. An
    ///   entry is the index of a decoded channel, or [`SILENT_CHANNEL`] for a
    ///   channel that stays silent. Several output channels may name the
    ///   same decoded channel.
    ///   Entries after the first `channels` are ignored.
    ///
    /// The layout is checked with [`ChannelLayout::new`]. An invalid layout
    /// is an error of kind [`BadArg`](crate::ErrorKind::BadArg).
    pub fn new(
        sampling_rate: SampleRate,
        channels: usize,
        streams: usize,
        coupled_streams: usize,
        mapping: &[u8],
    ) -> Result<Self, Error> {
        let layout = ChannelLayout::new(channels, streams, coupled_streams, mapping)?;
        Self::from_layout(sampling_rate, &layout)
    }

    /// Creates a decoder from the channel mapping table of an Ogg Opus
    /// header, for example one that [`ChannelMappingTable::parse`] read.
    ///
    /// The table is checked like the arguments of [`new`](Self::new). In
    /// addition, `table.mapping` must hold exactly `table.channels` entries.
    pub fn from_mapping_table(
        sampling_rate: SampleRate,
        table: &ChannelMappingTable,
    ) -> Result<Self, Error> {
        if table.mapping.len() != table.channels as usize {
            return Err(Error::bad_arg(
                "multistream layout: the mapping table length does not match the channel count",
            ));
        }
        Self::new(
            sampling_rate,
            table.channels as usize,
            table.stream_count as usize,
            table.coupled_count as usize,
            &table.mapping,
        )
    }

    /// Creates a decoder for a layout that was already checked, for example
    /// the [`layout`](super::MultistreamEncoder::layout) of an encoder.
    pub fn from_layout(sampling_rate: SampleRate, layout: &ChannelLayout) -> Result<Self, Error> {
        // Each stream decoder is built in place, in the memory of the `Vec`
        // (`OpusDecoder::init`). Without `heap` a decoder is 52 KB or more,
        // and `OpusDecoder::new` would build it on the stack first.
        let mut decoders: Vec<OpusDecoder> = Vec::with_capacity(layout.streams());
        for s in 0..layout.streams() {
            let stream_channels =
                if s < layout.coupled_streams() { Channels::Stereo } else { Channels::Mono };
            OpusDecoder::init(&mut decoders.spare_capacity_mut()[0], sampling_rate, stream_channels)?;
            // SAFETY: `init` succeeded, so it initialized the first element
            // after the `s` decoders of the `Vec`.
            unsafe { decoders.set_len(s + 1) };
        }
        let max_frame = sampling_rate.max_frame_size();
        Ok(Self {
            outputs: ChannelsByEntry::new(layout),
            layout: layout.clone(),
            sampling_rate,
            decoders,
            buf: vec![0.0; 2 * max_frame],
        })
    }

    /// The channel layout this decoder was built with.
    pub fn layout(&self) -> &ChannelLayout {
        &self.layout
    }

    /// The number of output channels: [`ChannelLayout::channels`] of the
    /// layout.
    pub fn channels(&self) -> usize {
        self.layout.channels()
    }

    /// The sampling rate of the output.
    pub fn sampling_rate(&self) -> SampleRate {
        self.sampling_rate
    }

    /// Decodes one multistream packet into interleaved `f32` samples:
    /// libopus `opus_multistream_decode_float`.
    ///
    /// `frame_size` is the room in `out` in samples per channel. It must be
    /// at least the duration of the packet, and `out` must hold
    /// `frame_size * channels` samples. A `frame_size` above 120 ms counts
    /// as 120 ms. Returns the number of samples per channel written.
    ///
    /// An empty `packet` stands for a lost packet. Every stream then conceals
    /// `frame_size` samples, which must be a multiple of 2.5 ms.
    ///
    /// The packet is checked as a whole before any stream is decoded, so a
    /// malformed packet is an error that leaves the decoder as it was. The
    /// output is not clipped, as in [`OpusDecoder::decode`].
    pub fn decode(
        &mut self,
        packet: &[u8],
        frame_size: usize,
        out: &mut [f32],
    ) -> Result<usize, Error> {
        let frame_size = self.usable_frame_size(frame_size, out.len())?;
        let channels = self.layout.channels();
        self.decode_native(packet, frame_size, &mut InterleavedSink { out, channels }, false, false)
    }

    /// Decodes a sequence of multistream packets into contiguous interleaved
    /// `f32` frames (`frame_size * channels` floats per packet slot), running
    /// the independent Opus streams concurrently across OS threads.
    ///
    /// Bit-exact with calling [`decode`](Self::decode) on each packet in order.
    /// `samples_out` receives the decoded sample count per channel for each
    /// packet. Packets of length 0 are concealed for `frame_size` samples.
    #[cfg(feature = "std")]
    pub fn decode_batch(
        &mut self,
        packets: &[&[u8]],
        frame_size: usize,
        out: &mut [f32],
        samples_out: &mut [usize],
    ) -> Result<(), Error> {
        if packets.len() != samples_out.len() {
            return Err(Error::BAD_ARG);
        }
        if packets.is_empty() {
            return Ok(());
        }
        if frame_size == 0 {
            return Err(Error::INVALID_FRAME_SIZE);
        }
        let max_fs = frame_size.min(self.sampling_rate.max_frame_size());
        let channels = self.layout.channels();
        let streams = self.layout.streams();
        let coupled_streams = self.layout.coupled_streams();
        let frame_stride = max_fs.checked_mul(channels).ok_or(Error::BUFFER_TOO_SMALL)?;
        let need_out = frame_stride.checked_mul(packets.len()).ok_or(Error::BUFFER_TOO_SMALL)?;
        if out.len() < need_out {
            return Err(Error::BUFFER_TOO_SMALL);
        }

        if streams <= 1 || packets.len() < 4 {
            for (p, pkt) in packets.iter().enumerate() {
                let dst = &mut out[p * frame_stride..(p + 1) * frame_stride];
                samples_out[p] = self.decode(pkt, max_fs, dst)?;
            }
            return Ok(());
        }

        const CHUNK: usize = 256;
        let sampling_rate = self.sampling_rate;
        let chunk_cap = packets.len().min(CHUNK);

        // Precompute output-channel -> (stream, channel_in_stream) map once for fast interleave.
        let mut chan_map: Vec<Option<(usize, usize, usize)>> = vec![None; channels];
        for s in 0..streams {
            if s < coupled_streams {
                for &c in self.outputs.with_entry(2 * s) {
                    if (c as usize) < channels {
                        chan_map[c as usize] = Some((s, 2, 0));
                    }
                }
                for &c in self.outputs.with_entry(2 * s + 1) {
                    if (c as usize) < channels {
                        chan_map[c as usize] = Some((s, 2, 1));
                    }
                }
            } else {
                for &c in self.outputs.with_entry(s + coupled_streams) {
                    if (c as usize) < channels {
                        chan_map[c as usize] = Some((s, 1, 0));
                    }
                }
            }
        }
        // Standard 5.1 (6ch, 4 streams, 2 coupled: [FL,FR], [BL,BR], [C], [LFE] -> [0,4,1,2,3,5]).
        let fast_51_std = channels == 6
            && streams == 4
            && coupled_streams == 2
            && chan_map == [
                Some((0, 2, 0)),
                Some((2, 1, 0)),
                Some((0, 2, 1)),
                Some((1, 2, 0)),
                Some((1, 2, 1)),
                Some((3, 1, 0)),
            ];
        // Also support Vorbis 5.1 order (mapping [0,4,1,2,3,5]: L,C,R,RL,RR,LFE).
        let fast_51_vorbis = channels == 6
            && streams == 4
            && coupled_streams == 2
            && chan_map == [
                Some((0, 2, 0)),
                Some((1, 2, 0)),
                Some((1, 2, 1)),
                Some((2, 1, 0)),
                Some((0, 2, 1)),
                Some((3, 1, 0)),
            ];
        // Vorbis/RFC 7845 7.1 (mapping [0,6,1,2,3,4,5,7]: FL,C,FR,RL,RR,SL,SR,LFE).
        let fast_71_vorbis = channels == 8
            && streams == 5
            && coupled_streams == 3
            && chan_map == [
                Some((0, 2, 0)),
                Some((3, 1, 0)),
                Some((0, 2, 1)),
                Some((1, 2, 0)),
                Some((1, 2, 1)),
                Some((2, 2, 0)),
                Some((2, 2, 1)),
                Some((4, 1, 0)),
            ];
        // WAVEFORMATEXTENSIBLE 7.1 (mapping [0,1,6,7,2,3,4,5]: FL,FR,C,LFE,RL,RR,SL,SR).
        let fast_71_wav = channels == 8
            && streams == 5
            && coupled_streams == 3
            && chan_map == [
                Some((0, 2, 0)),
                Some((0, 2, 1)),
                Some((3, 1, 0)),
                Some((4, 1, 0)),
                Some((1, 2, 0)),
                Some((1, 2, 1)),
                Some((2, 2, 0)),
                Some((2, 2, 1)),
            ];

        // Size stream scratch lazily to the actual packet duration of each
        // chunk (growing only when a chunk holds longer packets), keeping
        // per-stream buffers hot in L2/L3 even when callers pass `frame_size = 5760`.
        let mut stream_outs: Vec<Vec<f32>> = (0..streams).map(|_| Vec::new()).collect();

        // Partition output chunks across `streams` workers once so a single
        // `std::thread::scope` executes both decode and interleave for every chunk.
        let num_chunks = packets.len().div_ceil(CHUNK);
        let mut worker_out_chunks: Vec<Vec<&mut [f32]>> =
            (0..streams).map(|_| Vec::with_capacity(num_chunks)).collect();
        for oc in out[..packets.len() * frame_stride].chunks_mut(CHUNK * frame_stride) {
            let cn = oc.len() / frame_stride;
            let per = cn.div_ceil(streams);
            let mut assigned = 0usize;
            for (w, slice) in oc.chunks_mut(per * frame_stride).enumerate() {
                worker_out_chunks[w].push(slice);
                assigned += 1;
            }
            while assigned < streams {
                worker_out_chunks[assigned].push(&mut []);
                assigned += 1;
            }
        }

        // Shared per-chunk metadata synchronized via `Barrier` (written only by
        // stream 0 before the start barrier, read-only while workers run).
        struct ChunkMeta {
            ranges: Vec<(usize, usize)>,
            samples: Vec<usize>,
            n: usize,
            chunk_max_fs: usize,
            stop: bool,
            first_err: Option<Error>,
        }
        let meta = std::sync::RwLock::new(ChunkMeta {
            ranges: vec![(0usize, 0usize); chunk_cap * streams],
            samples: vec![0usize; chunk_cap],
            n: 0,
            chunk_max_fs: 0,
            stop: false,
            first_err: None,
        });
        // Reuse the same `stream_outs` across chunks via `RwLock` (uncontended:
        // locked once per chunk, never per packet).
        let stream_bufs: Vec<std::sync::RwLock<Vec<f32>>> = stream_outs
            .drain(..)
            .map(std::sync::RwLock::new)
            .collect();
        let barrier = std::sync::Barrier::new(streams);
        let failed = std::sync::atomic::AtomicBool::new(false);
        let map_ref = chan_map.as_slice();
        let meta_ref = &meta;
        let barrier_ref = &barrier;
        let failed_ref = &failed;
        let bufs_ref = &stream_bufs;
        let mut out_err: Option<Error> = None;

        // Pre-validate chunk 0? Validation happens on stream 0 inside the scope
        // so threads are spawned exactly once per `decode_batch`.
        std::thread::scope(|scope| {
            let mut dec_it = self.decoders.iter_mut();
            let mut wo_it = worker_out_chunks.into_iter();
            let dec0 = dec_it.next().unwrap();
            let wo0 = wo_it.next().unwrap();

            let mut handles = Vec::with_capacity(streams - 1);
            for (s, (dec, wo)) in (1..streams).zip(dec_it.zip(wo_it)) {
                let sc = if s < coupled_streams { 2 } else { 1 };
                let self_delim = s != streams - 1;
                let h = scope.spawn(move || {
                    for (c_idx, dst_slice) in wo.into_iter().enumerate() {
                        barrier_ref.wait();
                        let (n, chunk_max_fs, base, stop) = {
                            let m = meta_ref.read().unwrap();
                            (m.n, m.chunk_max_fs, c_idx * CHUNK, m.stop)
                        };
                        if stop {
                            return;
                        }
                        let pkt_chunk = &packets[base..base + n];
                        let p_stride = chunk_max_fs * sc;
                        // Decode stream `s` into its private buffer (read lock on `meta` allows full parallelism).
                        {
                            let mut sout = bufs_ref[s].write().unwrap();
                            let need = n * p_stride;
                            if sout.len() < need {
                                sout.resize(need, 0.0);
                            }
                            let m = meta_ref.read().unwrap();
                            for (p, pkt) in pkt_chunk.iter().enumerate() {
                                let slice = if pkt.is_empty() {
                                    &[]
                                } else {
                                    let (off, len) = m.ranges[p * streams + s];
                                    &pkt[off..off + len]
                                };
                                let dst = &mut sout[p * p_stride..(p + 1) * p_stride];
                                if let Err(e) = dec.decode_native(
                                    slice,
                                    chunk_max_fs,
                                    dst,
                                    false,
                                    self_delim,
                                    false,
                                ) {
                                    drop(m);
                                    let mut mw = meta_ref.write().unwrap();
                                    if mw.first_err.is_none() {
                                        mw.first_err = Some(e);
                                    }
                                    failed_ref.store(true, std::sync::atomic::Ordering::Release);
                                    break;
                                }
                            }
                        }
                        barrier_ref.wait();
                        if failed_ref.load(std::sync::atomic::Ordering::Acquire) {
                            return;
                        }
                        // Interleave worker `s`'s slice of packets while all streams stay hot in cache.
                        let per = n.div_ceil(streams);
                        let p_start = s * per;
                        let p_count = n.saturating_sub(p_start).min(per);
                        if p_count > 0 {
                            let m = meta_ref.read().unwrap();
                            let s0 = bufs_ref[0].read().unwrap();
                            let s1 = bufs_ref[1].read().unwrap();
                            let s2_g = (streams > 2).then(|| bufs_ref[2].read().unwrap());
                            let s3_g = (streams > 3).then(|| bufs_ref[3].read().unwrap());
                            let s4_g = (streams > 4).then(|| bufs_ref[4].read().unwrap());
                            let st0 = chunk_max_fs * if 0 < coupled_streams { 2 } else { 1 };
                            let st1 = chunk_max_fs * if 1 < coupled_streams { 2 } else { 1 };
                            let st2 = chunk_max_fs * if 2 < coupled_streams { 2 } else { 1 };
                            let st3 = chunk_max_fs * if 3 < coupled_streams { 2 } else { 1 };
                            let st4 = chunk_max_fs * if 4 < coupled_streams { 2 } else { 1 };
                            for lp in 0..p_count {
                                let p = p_start + lp;
                                let samples = m.samples[p];
                                let dst = &mut dst_slice
                                    [lp * frame_stride..lp * frame_stride + samples * channels];
                                if fast_51_std || fast_51_vorbis {
                                    let b0 = &s0[p * st0..p * st0 + samples * 2];
                                    let b1 = &s1[p * st1..p * st1 + samples * 2];
                                    let b2 = &s2_g.as_deref().unwrap()[p * st2..p * st2 + samples];
                                    let b3 = &s3_g.as_deref().unwrap()[p * st3..p * st3 + samples];
                                    let (rows, _) = dst.as_chunks_mut::<6>();
                                    let (p0, _) = b0.as_chunks::<2>();
                                    let (p1, _) = b1.as_chunks::<2>();
                                    if fast_51_vorbis {
                                        for i in 0..samples {
                                            rows[i] =
                                                [p0[i][0], p1[i][0], p1[i][1], b2[i], p0[i][1], b3[i]];
                                        }
                                    } else {
                                        for i in 0..samples {
                                            rows[i] =
                                                [p0[i][0], b2[i], p0[i][1], p1[i][0], p1[i][1], b3[i]];
                                        }
                                    }
                                } else if fast_71_vorbis || fast_71_wav {
                                    let b0 = &s0[p * st0..p * st0 + samples * 2];
                                    let b1 = &s1[p * st1..p * st1 + samples * 2];
                                    let b2 = &s2_g.as_deref().unwrap()[p * st2..p * st2 + samples * 2];
                                    let b3 = &s3_g.as_deref().unwrap()[p * st3..p * st3 + samples];
                                    let b4 = &s4_g.as_deref().unwrap()[p * st4..p * st4 + samples];
                                    let (rows, _) = dst.as_chunks_mut::<8>();
                                    let (p0, _) = b0.as_chunks::<2>();
                                    let (p1, _) = b1.as_chunks::<2>();
                                    let (p2, _) = b2.as_chunks::<2>();
                                    if fast_71_vorbis {
                                        for i in 0..samples {
                                            rows[i] = [
                                                p0[i][0], b3[i], p0[i][1], p1[i][0],
                                                p1[i][1], p2[i][0], p2[i][1], b4[i],
                                            ];
                                        }
                                    } else {
                                        for i in 0..samples {
                                            rows[i] = [
                                                p0[i][0], p0[i][1], b3[i], b4[i],
                                                p1[i][0], p1[i][1], p2[i][0], p2[i][1],
                                            ];
                                        }
                                    }
                                } else {
                                    let guards: Vec<_> =
                                        bufs_ref.iter().map(|b| b.read().unwrap()).collect();
                                    for (i, row) in dst.chunks_exact_mut(channels).enumerate() {
                                        for (c, slot) in row.iter_mut().enumerate() {
                                            *slot = match map_ref[c] {
                                                Some((st_idx, st, ch)) => {
                                                    let stride = chunk_max_fs * st;
                                                    guards[st_idx][p * stride + i * st + ch]
                                                }
                                                None => 0.0,
                                            };
                                        }
                                    }
                                }
                            }
                        }
                        barrier_ref.wait();
                    }
                });
                handles.push(h);
            }

            // Stream 0 on the calling thread coordinates validation/splitting per chunk.
            let sc0 = if 0 < coupled_streams { 2 } else { 1 };
            for (c_idx, dst_slice) in wo0.into_iter().enumerate() {
                let base = c_idx * CHUNK;
                let n = (packets.len() - base).min(CHUNK);
                let pkt_chunk = &packets[base..base + n];
                let mut chunk_max_fs = 0usize;
                let mut val_err: Option<Error> = None;
                {
                    let mut m = meta_ref.write().unwrap();
                    m.n = n;
                    for (p, pkt) in pkt_chunk.iter().enumerate() {
                        if pkt.is_empty() {
                            m.samples[p] = max_fs;
                            chunk_max_fs = max_fs;
                        } else if pkt.len() < 2 * streams - 1 {
                            val_err = Some(Error::INVALID_PACKET);
                            break;
                        } else {
                            match packet::multistream_split(
                                pkt,
                                streams,
                                sampling_rate,
                                &mut m.ranges[p * streams..(p + 1) * streams],
                            ) {
                                Ok(samples) if samples <= max_fs => {
                                    m.samples[p] = samples;
                                    chunk_max_fs = chunk_max_fs.max(samples);
                                }
                                Ok(_) => {
                                    val_err = Some(Error::FRAME_SIZE_TOO_SMALL);
                                    break;
                                }
                                Err(e) => {
                                    val_err = Some(e);
                                    break;
                                }
                            }
                        }
                    }
                    if let Some(e) = val_err {
                        m.stop = true;
                        m.first_err = Some(e);
                    } else {
                        if chunk_max_fs == 0 {
                            chunk_max_fs = max_fs;
                        }
                        m.chunk_max_fs = chunk_max_fs;
                        samples_out[base..base + n].copy_from_slice(&m.samples[..n]);
                    }
                }
                barrier_ref.wait();
                if val_err.is_some() {
                    break;
                }
                let p_stride0 = chunk_max_fs * sc0;
                {
                    let mut sout = bufs_ref[0].write().unwrap();
                    let need = n * p_stride0;
                    if sout.len() < need {
                        sout.resize(need, 0.0);
                    }
                    let m = meta_ref.read().unwrap();
                    for (p, pkt) in pkt_chunk.iter().enumerate() {
                        let slice = if pkt.is_empty() {
                            &[]
                        } else {
                            let (off, len) = m.ranges[p * streams];
                            &pkt[off..off + len]
                        };
                        let dst = &mut sout[p * p_stride0..(p + 1) * p_stride0];
                        if let Err(e) =
                            dec0.decode_native(slice, chunk_max_fs, dst, false, true, false)
                        {
                            drop(m);
                            let mut mw = meta_ref.write().unwrap();
                            if mw.first_err.is_none() {
                                mw.first_err = Some(e);
                            }
                            failed_ref.store(true, std::sync::atomic::Ordering::Release);
                            break;
                        }
                    }
                }
                barrier_ref.wait();
                if failed_ref.load(std::sync::atomic::Ordering::Acquire) {
                    break;
                }
                let per = n.div_ceil(streams);
                let p_count = n.min(per);
                if p_count > 0 {
                    let m = meta_ref.read().unwrap();
                    let s0 = bufs_ref[0].read().unwrap();
                    let s1 = bufs_ref[1].read().unwrap();
                    let s2_g = (streams > 2).then(|| bufs_ref[2].read().unwrap());
                    let s3_g = (streams > 3).then(|| bufs_ref[3].read().unwrap());
                    let s4_g = (streams > 4).then(|| bufs_ref[4].read().unwrap());
                    let st0 = chunk_max_fs * if 0 < coupled_streams { 2 } else { 1 };
                    let st1 = chunk_max_fs * if 1 < coupled_streams { 2 } else { 1 };
                    let st2 = chunk_max_fs * if 2 < coupled_streams { 2 } else { 1 };
                    let st3 = chunk_max_fs * if 3 < coupled_streams { 2 } else { 1 };
                    let st4 = chunk_max_fs * if 4 < coupled_streams { 2 } else { 1 };
                    for p in 0..p_count {
                        let samples = m.samples[p];
                        let dst =
                            &mut dst_slice[p * frame_stride..p * frame_stride + samples * channels];
                        if fast_51_std || fast_51_vorbis {
                            let b0 = &s0[p * st0..p * st0 + samples * 2];
                            let b1 = &s1[p * st1..p * st1 + samples * 2];
                            let b2 = &s2_g.as_deref().unwrap()[p * st2..p * st2 + samples];
                            let b3 = &s3_g.as_deref().unwrap()[p * st3..p * st3 + samples];
                            let (rows, _) = dst.as_chunks_mut::<6>();
                            let (p0, _) = b0.as_chunks::<2>();
                            let (p1, _) = b1.as_chunks::<2>();
                            if fast_51_vorbis {
                                for i in 0..samples {
                                    rows[i] =
                                        [p0[i][0], p1[i][0], p1[i][1], b2[i], p0[i][1], b3[i]];
                                }
                            } else {
                                for i in 0..samples {
                                    rows[i] =
                                        [p0[i][0], b2[i], p0[i][1], p1[i][0], p1[i][1], b3[i]];
                                }
                            }
                        } else if fast_71_vorbis || fast_71_wav {
                            let b0 = &s0[p * st0..p * st0 + samples * 2];
                            let b1 = &s1[p * st1..p * st1 + samples * 2];
                            let b2 = &s2_g.as_deref().unwrap()[p * st2..p * st2 + samples * 2];
                            let b3 = &s3_g.as_deref().unwrap()[p * st3..p * st3 + samples];
                            let b4 = &s4_g.as_deref().unwrap()[p * st4..p * st4 + samples];
                            let (rows, _) = dst.as_chunks_mut::<8>();
                            let (p0, _) = b0.as_chunks::<2>();
                            let (p1, _) = b1.as_chunks::<2>();
                            let (p2, _) = b2.as_chunks::<2>();
                            if fast_71_vorbis {
                                for i in 0..samples {
                                    rows[i] = [
                                        p0[i][0], b3[i], p0[i][1], p1[i][0],
                                        p1[i][1], p2[i][0], p2[i][1], b4[i],
                                    ];
                                }
                            } else {
                                for i in 0..samples {
                                    rows[i] = [
                                        p0[i][0], p0[i][1], b3[i], b4[i],
                                        p1[i][0], p1[i][1], p2[i][0], p2[i][1],
                                    ];
                                }
                            }
                        } else {
                            let guards: Vec<_> =
                                bufs_ref.iter().map(|b| b.read().unwrap()).collect();
                            for (i, row) in dst.chunks_exact_mut(channels).enumerate() {
                                for (c, slot) in row.iter_mut().enumerate() {
                                    *slot = match map_ref[c] {
                                        Some((st_idx, st, ch)) => {
                                            let stride = chunk_max_fs * st;
                                            guards[st_idx][p * stride + i * st + ch]
                                        }
                                        None => 0.0,
                                    };
                                }
                            }
                        }
                    }
                }
                barrier_ref.wait();
            }
            for h in handles {
                let _ = h.join();
            }
            out_err = meta_ref.write().unwrap().first_err.take();
        });
        if let Some(e) = out_err {
            return Err(e);
        }
        Ok(())
    }

    /// Decodes a sequence of multistream packets into contiguous interleaved
    /// `f32` frames across `threads` OS threads by splitting `packets` into
    /// time chunks with `preroll_frames` of preroll (RFC 7845 §4.5).
    ///
    /// Pass `threads == 0` to use [`std::thread::available_parallelism`].
    /// Unlike [`decode_batch`](Self::decode_batch) (which is bit-exact with
    /// sequential [`decode`](Self::decode)), chunks after chunk 0 start from a
    /// reset decoder warmed up with `preroll_frames` preceding packets, trading
    /// tiny boundary convergence error (typically `-50` to `-85 dB` for 4–12
    /// preroll frames) for near-linear scaling across all CPU cores and streams.
    ///
    /// On return, `self` holds the decoder state after the final packet (unless
    /// an error occurred).
    #[cfg(feature = "std")]
    pub fn decode_batch_preroll(
        &mut self,
        packets: &[&[u8]],
        frame_size: usize,
        preroll_frames: usize,
        threads: usize,
        out: &mut [f32],
        samples_out: &mut [usize],
    ) -> Result<(), Error> {
        if packets.len() != samples_out.len() {
            return Err(Error::BAD_ARG);
        }
        if packets.is_empty() {
            return Ok(());
        }
        if frame_size == 0 {
            return Err(Error::INVALID_FRAME_SIZE);
        }
        let max_fs = frame_size.min(self.sampling_rate.max_frame_size());
        let channels = self.layout.channels();
        let frame_stride = max_fs.checked_mul(channels).ok_or(Error::BUFFER_TOO_SMALL)?;
        let need_out = frame_stride.checked_mul(packets.len()).ok_or(Error::BUFFER_TOO_SMALL)?;
        if out.len() < need_out {
            return Err(Error::BUFFER_TOO_SMALL);
        }

        let want_threads = if threads == 0 {
            std::thread::available_parallelism().map(usize::from).unwrap_or(1)
        } else {
            threads
        };
        let eff_threads = want_threads.min((packets.len() / 64).max(1));
        if eff_threads <= 1 {
            self.reset_state();
            for (p, pkt) in packets.iter().enumerate() {
                let dst = &mut out[p * frame_stride..(p + 1) * frame_stride];
                samples_out[p] = self.decode(pkt, max_fs, dst)?;
            }
            return Ok(());
        }

        let sampling_rate = self.sampling_rate;
        let layout = self.layout.clone();
        let complexity = self.complexity();
        let gain = self.gain();
        let disable_inv = self.phase_inversion_disabled();
        let per = packets.len().div_ceil(eff_threads);
        let n_chunks = packets.len().div_ceil(per);
        let first_err = std::sync::Mutex::new(None::<Error>);

        self.reset_state();
        let err_ref = &first_err;
        std::thread::scope(|scope| {
            let mut out_chunks: Vec<&mut [f32]> =
                out[..need_out].chunks_mut(per * frame_stride).collect();
            let mut smp_chunks: Vec<&mut [usize]> = samples_out.chunks_mut(per).collect();
            let last_out = out_chunks.pop().unwrap();
            let last_smp = smp_chunks.pop().unwrap();

            let mut handles = Vec::with_capacity(n_chunks - 1);
            for (t, (dst_chunk, smp_chunk)) in out_chunks.into_iter().zip(smp_chunks).enumerate() {
                let start = t * per;
                let end = (start + per).min(packets.len());
                let pre = if start == 0 { 0 } else { start.saturating_sub(preroll_frames) };
                let layout = &layout;
                handles.push(scope.spawn(move || {
                    let mut dec = match Self::from_layout(sampling_rate, layout) {
                        Ok(d) => d,
                        Err(e) => {
                            let mut slot = err_ref.lock().unwrap();
                            if slot.is_none() {
                                *slot = Some(e);
                            }
                            return;
                        }
                    };
                    let _ = dec.set_complexity(complexity);
                    dec.set_gain(gain);
                    dec.set_phase_inversion_disabled(disable_inv);
                    let mut discard = vec![0.0f32; frame_stride];
                    for &pkt in &packets[pre..start] {
                        if let Err(e) = dec.decode(pkt, max_fs, &mut discard) {
                            let mut slot = err_ref.lock().unwrap();
                            if slot.is_none() {
                                *slot = Some(e);
                            }
                            return;
                        }
                    }
                    for (lp, &pkt) in packets[start..end].iter().enumerate() {
                        let dst = &mut dst_chunk[lp * frame_stride..(lp + 1) * frame_stride];
                        match dec.decode(pkt, max_fs, dst) {
                            Ok(s) => smp_chunk[lp] = s,
                            Err(e) => {
                                let mut slot = err_ref.lock().unwrap();
                                if slot.is_none() {
                                    *slot = Some(e);
                                }
                                return;
                            }
                        }
                    }
                }));
            }

            // Final chunk runs on the calling thread using `self`, so `self`
            // holds the end-of-stream state when `decode_batch_preroll` returns.
            let last_start = (n_chunks - 1) * per;
            let last_pre = if last_start == 0 {
                0
            } else {
                last_start.saturating_sub(preroll_frames)
            };
            let mut discard = vec![0.0f32; frame_stride];
            for &pkt in &packets[last_pre..last_start] {
                if let Err(e) = self.decode(pkt, max_fs, &mut discard) {
                    let mut slot = err_ref.lock().unwrap();
                    if slot.is_none() {
                        *slot = Some(e);
                    }
                    break;
                }
            }
            if err_ref.lock().unwrap().is_none() {
                for (lp, &pkt) in packets[last_start..].iter().enumerate() {
                    let dst = &mut last_out[lp * frame_stride..(lp + 1) * frame_stride];
                    match self.decode(pkt, max_fs, dst) {
                        Ok(s) => last_smp[lp] = s,
                        Err(e) => {
                            let mut slot = err_ref.lock().unwrap();
                            if slot.is_none() {
                                *slot = Some(e);
                            }
                            break;
                        }
                    }
                }
            }
            for h in handles {
                let _ = h.join();
            }
        });
        if let Some(e) = first_err.into_inner().unwrap() {
            return Err(e);
        }
        Ok(())
    }

    /// [`decode`](Self::decode) with 16-bit output: libopus
    /// `opus_multistream_decode`.
    ///
    /// As in libopus, each stream is soft-clipped before it is rounded to 16
    /// bits, so that a peak beyond full scale is rounded off instead of cut
    /// ([`pcm_soft_clip`](crate::pcm_soft_clip)).
    pub fn decode_i16(
        &mut self,
        packet: &[u8],
        frame_size: usize,
        out: &mut [i16],
    ) -> Result<usize, Error> {
        let frame_size = self.usable_frame_size(frame_size, out.len())?;
        let channels = self.layout.channels();
        self.decode_native(packet, frame_size, &mut InterleavedSink { out, channels }, false, true)
    }

    /// Rebuilds a lost packet from the forward error correction (FEC) data
    /// of the packet after it: libopus `opus_multistream_decode_float` with
    /// `decode_fec = 1`.
    ///
    /// `packet` is the packet received after the lost one. `frame_size` is
    /// the duration that was lost in samples per channel, a multiple of
    /// 2.5 ms. It must be at least the duration of `packet`, as in libopus.
    /// Exactly `frame_size` samples per channel are written.
    ///
    /// Each stream decides by itself: a stream whose packet carries a copy
    /// of the lost frame decodes it, every other stream conceals the loss
    /// (see [`OpusDecoder::decode_fec`]). Decode `packet` itself with
    /// [`decode`](Self::decode) afterwards.
    pub fn decode_fec(
        &mut self,
        packet: &[u8],
        frame_size: usize,
        out: &mut [f32],
    ) -> Result<usize, Error> {
        let frame_size = self.usable_frame_size(frame_size, out.len())?;
        let channels = self.layout.channels();
        self.decode_native(packet, frame_size, &mut InterleavedSink { out, channels }, true, false)
    }

    /// [`decode_fec`](Self::decode_fec) with 16-bit output: libopus
    /// `opus_multistream_decode` with `decode_fec = 1`.
    pub fn decode_fec_i16(
        &mut self,
        packet: &[u8],
        frame_size: usize,
        out: &mut [i16],
    ) -> Result<usize, Error> {
        let frame_size = self.usable_frame_size(frame_size, out.len())?;
        let channels = self.layout.channels();
        self.decode_native(packet, frame_size, &mut InterleavedSink { out, channels }, true, true)
    }

    /// Decodes one multistream packet into interleaved 24-bit samples held
    /// in 32-bit integers: libopus `opus_multistream_decode24`. Each sample
    /// is scaled by 2^23 and rounded, without soft clipping and without a
    /// limit to 24 bits; see [`OpusDecoder::decode24`].
    pub fn decode24(
        &mut self,
        packet: &[u8],
        frame_size: usize,
        out: &mut [i32],
    ) -> Result<usize, Error> {
        let frame_size = self.usable_frame_size(frame_size, out.len())?;
        let channels = self.layout.channels();
        self.decode_native(packet, frame_size, &mut InterleavedSink { out, channels }, false, false)
    }

    /// [`decode_fec`](Self::decode_fec) with 24-bit output: libopus
    /// `opus_multistream_decode24` with `decode_fec = 1`.
    pub fn decode_fec24(
        &mut self,
        packet: &[u8],
        frame_size: usize,
        out: &mut [i32],
    ) -> Result<usize, Error> {
        let frame_size = self.usable_frame_size(frame_size, out.len())?;
        let channels = self.layout.channels();
        self.decode_native(packet, frame_size, &mut InterleavedSink { out, channels }, true, false)
    }

    /// The final range values of all streams after the last packet,
    /// combined with XOR: libopus `OPUS_GET_FINAL_RANGE`. For a packet that
    /// both read correctly it equals the encoder's
    /// [`MultistreamEncoder::final_range`](super::MultistreamEncoder::final_range).
    pub fn final_range(&self) -> u32 {
        self.decoders.iter().fold(0, |acc, dec| acc ^ dec.final_range())
    }

    /// libopus `OPUS_GET_LAST_PACKET_DURATION` of a multistream decoder: the
    /// [`OpusDecoder::last_packet_duration`] of the first stream decoder, in
    /// samples per channel. All streams of a packet last equally long, so
    /// after a decode call that succeeded it is the duration that call
    /// wrote.
    pub fn last_packet_duration(&self) -> usize {
        self.decoders.first().map_or(0, OpusDecoder::last_packet_duration)
    }

    /// libopus `OPUS_GET_BANDWIDTH` of a multistream decoder: the
    /// [`OpusDecoder::bandwidth`] of the first stream decoder, the audio
    /// bandwidth of the last packet of the first stream. `None` before the
    /// first packet and after [`reset_state`](Self::reset_state). Other
    /// streams can code another bandwidth; their decoders
    /// ([`stream_decoder`](Self::stream_decoder)) tell it.
    pub fn bandwidth(&self) -> Option<Bandwidth> {
        self.decoders.first().and_then(OpusDecoder::bandwidth)
    }

    /// libopus `OPUS_RESET_STATE`: every stream decoder forgets the stream
    /// decoded so far. The layout and the sampling rate stay.
    pub fn reset_state(&mut self) {
        for dec in &mut self.decoders {
            dec.reset_state();
        }
    }

    /// libopus `OPUS_SET_COMPLEXITY` of a multistream decoder: sets the decoder
    /// complexity of every stream decoder (see
    /// [`OpusDecoder::set_complexity`]). A value above 10 is refused with
    /// [`BadArg`](crate::ErrorKind::BadArg) and no stream changes.
    pub fn set_complexity(&mut self, complexity: u8) -> Result<(), Error> {
        if complexity > 10 {
            return Err(Error::INVALID_COMPLEXITY);
        }
        for dec in &mut self.decoders {
            dec.set_complexity(complexity)?;
        }
        Ok(())
    }

    /// libopus `OPUS_GET_COMPLEXITY` of a multistream decoder: the
    /// complexity of the first stream decoder.
    pub fn complexity(&self) -> u8 {
        self.decoders.first().map_or(0, OpusDecoder::complexity)
    }

    /// Sets the output gain of every stream, in 1/256 dB (Q8 dB). libopus
    /// `OPUS_SET_GAIN`. See [`OpusDecoder::set_gain`].
    pub fn set_gain(&mut self, gain: i16) {
        for dec in &mut self.decoders {
            dec.set_gain(gain);
        }
    }

    /// The output gain of the first stream. libopus `OPUS_GET_GAIN`.
    pub fn gain(&self) -> i16 {
        self.decoders.first().map_or(0, OpusDecoder::gain)
    }

    /// Disables phase inversion in the intensity stereo of every stream.
    /// libopus `OPUS_SET_PHASE_INVERSION_DISABLED`. See
    /// [`OpusDecoder::set_phase_inversion_disabled`].
    pub fn set_phase_inversion_disabled(&mut self, disabled: bool) {
        for dec in &mut self.decoders {
            dec.set_phase_inversion_disabled(disabled);
        }
    }

    /// Whether phase inversion is disabled in the first stream. libopus
    /// `OPUS_GET_PHASE_INVERSION_DISABLED`. At the start it is `false` when
    /// the first stream is coupled (stereo) and `true` when it is mono, as
    /// in libopus.
    pub fn phase_inversion_disabled(&self) -> bool {
        self.decoders.first().is_some_and(OpusDecoder::phase_inversion_disabled)
    }

    /// [`OpusDecoder::set_osce_bwe`] for every stream decoder (feature
    /// `osce-bwe`). libopus's multistream decoder does not forward
    /// `OPUS_SET_OSCE_BWE`; there each stream decoder must be set on its
    /// own.
    #[cfg(feature = "osce-bwe")]
    pub fn set_osce_bwe(&mut self, enabled: bool) {
        for dec in &mut self.decoders {
            dec.set_osce_bwe(enabled);
        }
    }

    /// The switch set with [`set_osce_bwe`](Self::set_osce_bwe), as the
    /// first stream decoder has it ([`OpusDecoder::osce_bwe`], feature
    /// `osce-bwe`). libopus's multistream decoder does not forward
    /// `OPUS_GET_OSCE_BWE`.
    #[cfg(feature = "osce-bwe")]
    pub fn osce_bwe(&self) -> bool {
        self.decoders.first().is_some_and(OpusDecoder::osce_bwe)
    }

    /// [`OpusDecoder::set_dnn_blob`] for every stream decoder: each one loads
    /// the model groups of this build that `blob` holds completely. Returns
    /// those groups, or [`BadArg`](crate::ErrorKind::BadArg) when the blob
    /// holds no complete group of this build, and then no stream changes.
    /// libopus's multistream decoder does not forward `OPUS_SET_DNN_BLOB`;
    /// there each stream decoder must load the blob on its own. Feature
    /// `deep-plc`, as for [`OpusDecoder::set_dnn_blob`].
    #[cfg(feature = "deep-plc")]
    pub fn set_dnn_blob(&mut self, blob: &crate::DnnBlob) -> Result<crate::DnnModels, Error> {
        // Every stream decoder has the same build, so the first one's
        // result is everyone's: when it fails, none would load.
        let mut loaded = Err(crate::dnn::models::ERR_NO_MODEL);
        for dec in &mut self.decoders {
            loaded = Ok(dec.set_dnn_blob(blob)?);
        }
        loaded
    }

    /// The model groups the first stream decoder has loaded
    /// ([`OpusDecoder::dnn_models`], feature `deep-plc`). After
    /// [`set_dnn_blob`](Self::set_dnn_blob) every stream decoder has the same
    /// ones.
    #[cfg(feature = "deep-plc")]
    pub fn dnn_models(&self) -> crate::DnnModels {
        self.decoders.first().map_or(crate::DnnModels::NONE, OpusDecoder::dnn_models)
    }

    /// The decoder of stream `stream`: libopus
    /// `OPUS_MULTISTREAM_GET_DECODER_STATE`. `None` when there is no such
    /// stream.
    pub fn stream_decoder(&self, stream: usize) -> Option<&OpusDecoder> {
        self.decoders.get(stream)
    }

    /// Like [`stream_decoder`](Self::stream_decoder), for changing the
    /// decoder of one stream.
    pub fn stream_decoder_mut(&mut self, stream: usize) -> Option<&mut OpusDecoder> {
        self.decoders.get_mut(stream)
    }

    /// The first steps of libopus `opus_multistream_decode_native`: reject a
    /// frame size of 0 and limit it to 120 ms. Then check that the output,
    /// which has room for `out_len` samples, holds that many samples per
    /// channel.
    fn usable_frame_size(&self, frame_size: usize, out_len: usize) -> Result<usize, Error> {
        if frame_size == 0 {
            return Err(Error::INVALID_FRAME_SIZE);
        }
        // C: "Limit frame_size to avoid excessive stack allocations."
        let frame_size = frame_size.min(self.sampling_rate.max_frame_size());
        if out_len / self.layout.channels() < frame_size {
            return Err(Error::BUFFER_TOO_SMALL);
        }
        Ok(frame_size)
    }

    /// libopus `opus_multistream_decode_native`. `frame_size` has passed
    /// [`usable_frame_size`](Self::usable_frame_size).
    fn decode_native<K: ChannelSink>(
        &mut self,
        packet: &[u8],
        mut frame_size: usize,
        sink: &mut K,
        decode_fec: bool,
        soft_clip: bool,
    ) -> Result<usize, Error> {
        let Self { layout, outputs, sampling_rate, decoders, buf } = self;
        let streams = layout.streams();
        let coupled_streams = layout.coupled_streams();

        let do_plc = packet.is_empty();
        if !do_plc {
            // Every stream takes at least 1 byte, and every stream but the
            // last at least 2.
            if packet.len() < 2 * streams - 1 {
                return Err(Error::INVALID_PACKET);
            }
            // Nothing is decoded before the whole packet has been checked.
            let samples = packet::multistream_validate(packet, streams, *sampling_rate)?;
            if samples > frame_size {
                return Err(Error::FRAME_SIZE_TOO_SMALL);
            }
        }

        let mut rest = packet;
        for (s, dec) in decoders.iter_mut().enumerate() {
            let stream_channels = if s < coupled_streams { 2 } else { 1 };
            if !do_plc && rest.is_empty() {
                return Err(Error::internal(
                    "internal error: the packet ended before the last stream",
                ));
            }
            // Every stream but the last says how long it is.
            let self_delimited = s != streams - 1;
            let stream_buf = buf
                .get_mut(..frame_size * stream_channels)
                .ok_or(Error::internal("internal error: stream buffer too small"))?;
            let (samples, used) = dec.decode_native(
                rest,
                frame_size,
                stream_buf,
                decode_fec,
                self_delimited,
                soft_clip,
            )?;
            if !do_plc {
                rest = rest.get(used..).unwrap_or(&[]);
            }
            if samples == 0 {
                return Ok(0);
            }
            frame_size = samples;
            let stream_buf = &buf[..frame_size * stream_channels];
            // Copy each decoded channel to every output channel that uses
            // it: the left and the right channel of a coupled stream, or
            // the one channel of a mono stream.
            if s < coupled_streams {
                for &chan in outputs.with_entry(2 * s) {
                    sink.put(chan as usize, Some((stream_buf, 2, 0)), frame_size);
                }
                for &chan in outputs.with_entry(2 * s + 1) {
                    sink.put(chan as usize, Some((stream_buf, 2, 1)), frame_size);
                }
            } else {
                for &chan in outputs.with_entry(s + coupled_streams) {
                    sink.put(chan as usize, Some((stream_buf, 1, 0)), frame_size);
                }
            }
        }
        // Channels that no stream feeds are silent.
        for &chan in outputs.with_entry(SILENT_CHANNEL as usize) {
            sink.put(chan as usize, None, frame_size);
        }
        Ok(frame_size)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn table(channels: u8, stream_count: u8, coupled_count: u8, mapping: &[u8]) -> ChannelMappingTable {
        ChannelMappingTable::new(channels, stream_count, coupled_count, mapping)
    }

    #[test]
    fn new_builds_one_decoder_per_stream() {
        let ms = MultistreamDecoder::from_mapping_table(
            SampleRate::Hz48000,
            &table(6, 4, 2, &[0, 4, 1, 2, 3, 5]),
        )
        .unwrap();
        assert_eq!(ms.decoders.len(), 4);
        let stream_channels: Vec<Channels> = ms.decoders.iter().map(|d| d.channels()).collect();
        use Channels::{Mono, Stereo};
        assert_eq!(stream_channels, [Stereo, Stereo, Mono, Mono]);
        assert_eq!(ms.layout().channels(), 6);
        assert_eq!(ms.layout().mapping(), &[0, 4, 1, 2, 3, 5]);
        assert_eq!(ms.sampling_rate(), SampleRate::Hz48000);
        assert_eq!(ms.buf.len(), 2 * 5760);
        assert!(ms.stream_decoder(3).is_some());
        assert!(ms.stream_decoder(4).is_none());
    }

    /// `new`, `from_mapping_table` and `from_layout` build the same decoder.
    #[test]
    fn the_three_constructors_build_the_same_decoder() {
        let fs = SampleRate::Hz48000;
        let mapping = [0u8, 4, 1, 2, 3, 5];
        let layout = ChannelLayout::new(6, 4, 2, &mapping).unwrap();
        let decoders = [
            MultistreamDecoder::new(fs, 6, 4, 2, &mapping).unwrap(),
            MultistreamDecoder::from_mapping_table(fs, &table(6, 4, 2, &mapping)).unwrap(),
            MultistreamDecoder::from_layout(fs, &layout).unwrap(),
        ];
        for dec in &decoders {
            assert_eq!(dec.layout(), &layout);
            assert_eq!(dec.channels(), 6);
            assert_eq!(dec.decoders.len(), 4);
            assert_eq!(dec.sampling_rate(), fs);
            // Nothing decoded yet.
            assert_eq!(dec.bandwidth(), None);
            assert_eq!(dec.last_packet_duration(), 0);
        }
    }

    /// `bandwidth` and `last_packet_duration` are those of the first stream.
    #[test]
    fn bandwidth_and_duration_come_from_the_first_stream() {
        let mut ms = MultistreamDecoder::new(SampleRate::Hz48000, 2, 2, 0, &[0, 1]).unwrap();
        let mut out = vec![0.0f32; 2 * 5760];
        // Stream 0: SILK wideband 20 ms (configuration 9), stream 1: CELT
        // fullband 10 ms twice (configuration 30, code 1). No data: each
        // stream is concealed, and the packet lasts 20 ms.
        let packet = [9 << 3, 0, (30 << 3) | 1];
        assert_eq!(ms.decode(&packet, 5760, &mut out), Ok(960));
        assert_eq!(ms.bandwidth(), Some(Bandwidth::Wideband));
        assert_eq!(ms.last_packet_duration(), 960);
        assert_eq!(ms.stream_decoder(1).unwrap().bandwidth(), Some(Bandwidth::Fullband));
        // A loss of 10 ms keeps the bandwidth.
        assert_eq!(ms.decode(&[], 480, &mut out), Ok(480));
        assert_eq!(ms.bandwidth(), Some(Bandwidth::Wideband));
        assert_eq!(ms.last_packet_duration(), 480);
        ms.reset_state();
        assert_eq!(ms.bandwidth(), None);
    }

    #[test]
    fn new_rejects_invalid_tables() {
        // More coupled streams than streams.
        assert!(MultistreamDecoder::from_mapping_table(SampleRate::Hz48000, &table(2, 1, 2, &[0, 1])).is_err());
        // A mapping entry that names a decoded channel that does not exist.
        // The old decoder accepted this table and panicked while decoding.
        assert!(MultistreamDecoder::from_mapping_table(SampleRate::Hz48000, &table(1, 1, 0, &[5])).is_err());
        // No stream, no channel.
        assert!(MultistreamDecoder::from_mapping_table(SampleRate::Hz48000, &table(1, 0, 0, &[0])).is_err());
        assert!(MultistreamDecoder::from_mapping_table(SampleRate::Hz48000, &table(0, 1, 0, &[])).is_err());
        // The mapping does not have one entry per channel.
        assert!(MultistreamDecoder::from_mapping_table(SampleRate::Hz48000, &table(2, 1, 1, &[0])).is_err());
        assert!(MultistreamDecoder::from_mapping_table(SampleRate::Hz48000, &table(2, 1, 1, &[0, 1, 0])).is_err());
        assert!(MultistreamDecoder::from_mapping_table(SampleRate::Hz48000, &table(2, 1, 1, &[0, 1])).is_ok());
    }

    #[test]
    fn the_buffer_holds_120_ms_of_stereo_at_every_rate() {
        let wanted = [1920, 2880, 3840, 5760, 11520];
        for (fs, want) in SampleRate::ALL.iter().copied().zip(wanted) {
            let ms = MultistreamDecoder::new(fs, 1, 1, 0, &[0]).unwrap();
            assert_eq!(ms.buf.len(), want, "{fs:?}");
        }
    }

    #[test]
    fn sinks_write_one_channel_and_leave_the_others() {
        let src = [1.0f32, 2.0, 3.0, 4.0, 5.0, 6.0];
        let mut out = [9.0f32; 9];
        let mut sink = InterleavedSink { out: &mut out, channels: 3 };
        // Every second sample of `src`, to channel 1.
        sink.put(1, Some((&src, 2, 0)), 3);
        assert_eq!(out, [9.0, 1.0, 9.0, 9.0, 3.0, 9.0, 9.0, 5.0, 9.0]);
        let mut sink = InterleavedSink { out: &mut out, channels: 3 };
        // The other channel of the same pairs, to channel 2.
        sink.put(2, Some((&src, 2, 1)), 3);
        sink.put(0, None, 2);
        assert_eq!(out, [0.0, 1.0, 2.0, 0.0, 3.0, 4.0, 9.0, 5.0, 6.0]);

        let src = [0.5f32, -0.5, 2.0, -2.0];
        let mut out = [7i16; 8];
        let mut sink = InterleavedSink { out: &mut out, channels: 2 };
        sink.put(0, Some((&src, 1, 0)), 4);
        assert_eq!(out, [16384, 7, -16384, 7, 32767, 7, -32768, 7]);
        let mut sink = InterleavedSink { out: &mut out, channels: 2 };
        sink.put(1, None, 3);
        assert_eq!(out, [16384, 0, -16384, 0, 32767, 0, -32768, 7]);
    }

    #[test]
    fn sinks_do_not_panic_on_arguments_that_do_not_fit() {
        let src = [1.0f32; 4];
        let mut out = [0.0f32; 4];
        let mut sink = InterleavedSink { out: &mut out, channels: 2 };
        // A channel beyond the output.
        sink.put(9, Some((&src, 1, 0)), 4);
        // More samples than there are.
        sink.put(1, Some((&src, 1, 0)), 100);
        // Stride 0.
        sink.put(0, Some((&src, 0, 0)), 2);
        // A source channel beyond the stride.
        sink.put(0, Some((&src, 2, 2)), 2);
        // No samples.
        sink.put(0, Some((&[], 1, 0)), 2);
        let mut out = [0i16; 4];
        let mut sink = InterleavedSink { out: &mut out, channels: 0 };
        sink.put(9, None, 4);
        sink.put(0, Some((&src, 0, 0)), 100);
    }

    #[test]
    fn frame_size_and_output_length_are_checked() {
        let mut ms =
            MultistreamDecoder::new(SampleRate::Hz48000, 2, 2, 0, &[0, 1]).unwrap();
        let mut out = vec![0.0f32; 2 * 5760];
        // A frame size of 0.
        assert!(ms.decode(&[], 0, &mut out).is_err());
        // The output does not hold frame_size samples per channel.
        assert!(ms.decode(&[], 960, &mut out[..2 * 960 - 1]).is_err());
        assert_eq!(ms.decode(&[], 960, &mut out[..2 * 960]), Ok(960));
        // A lost duration that is not a multiple of 2.5 ms.
        assert!(ms.decode(&[], 961, &mut out).is_err());
        // More than 120 ms counts as 120 ms.
        assert_eq!(ms.decode(&[], 1_000_000, &mut out), Ok(5760));
        assert_eq!(ms.decode(&[], usize::MAX, &mut out), Ok(5760));
        let mut out16 = vec![0i16; 2 * 5760];
        assert_eq!(ms.decode_i16(&[], usize::MAX, &mut out16), Ok(5760));
        assert_eq!(ms.decode_fec(&[], 480, &mut out), Ok(480));
        assert_eq!(ms.decode_fec_i16(&[], 480, &mut out16), Ok(480));
        assert!(ms.decode_fec_i16(&[], 480, &mut out16[..959]).is_err());
    }

    #[test]
    fn packets_shorter_than_the_stream_count_allows_are_rejected() {
        // 3 streams need at least 2 + 2 + 1 bytes.
        let mut ms =
            MultistreamDecoder::new(SampleRate::Hz48000, 3, 3, 0, &[0, 1, 2]).unwrap();
        let mut out = vec![0.0f32; 3 * 960];
        for len in 1..5 {
            assert!(ms.decode(&[0u8; 8][..len], 960, &mut out).is_err(), "{len} bytes");
        }
        // Three SILK narrowband 10 ms streams without data: each is concealed.
        assert_eq!(ms.decode(&[0, 0, 0, 0, 0], 960, &mut out), Ok(480));
        // The room is smaller than the packet.
        assert!(ms.decode(&[0, 0, 0, 0, 0], 240, &mut out).is_err());
    }

    #[cfg(feature = "std")]
    #[test]
    fn decode_batch_matches_sequential() {
        // Test both Vorbis 5.1 ([0,4,1,2,3,5]) and standard 5.1 mappings,
        // including empty PLC packets, < 4 packets, and > CHUNK (1024) packets.
        for mapping in [[0u8, 4, 1, 2, 3, 5], [0u8, 2, 4, 1, 3, 5]] {
            let mut enc = crate::multistream::MultistreamEncoder::new(
                SampleRate::Hz48000,
                6,
                4,
                2,
                &mapping,
                crate::Application::Audio,
            )
            .unwrap();
            enc.set_bitrate(crate::Bitrate::BitsPerSecond(core::num::NonZeroU32::new(192_000).unwrap()));
            let frame_enc = 960usize;
            let frame_dec = 320usize;
            let mut pcm_in = vec![0.0f32; frame_enc * 6];
            let mut pkts: Vec<Vec<u8>> = Vec::with_capacity(1030);
            for p in 0..1030usize {
                if p == 5 || p == 1025 {
                    pkts.push(Vec::new());
                    continue;
                }
                for i in 0..frame_enc {
                    let t = (p * frame_enc + i) as f32 / 48_000.0;
                    for c in 0..6 {
                        pcm_in[i * 6 + c] = 0.15 * (2.0 * core::f32::consts::PI * (180.0 + c as f32 * 90.0) * t).sin();
                    }
                }
                let mut buf = vec![0u8; 4000];
                let len = enc.encode(&pcm_in, frame_enc, &mut buf).unwrap();
                buf.truncate(len);
                pkts.push(buf);
            }
            let refs: Vec<&[u8]> = pkts.iter().map(Vec::as_slice).collect();

            for &count in &[3usize, 16, 1030] {
                let mut dec_seq = MultistreamDecoder::new(SampleRate::Hz16000, 6, 4, 2, &mapping).unwrap();
                let mut dec_par = MultistreamDecoder::new(SampleRate::Hz16000, 6, 4, 2, &mapping).unwrap();
                let mut out_seq = vec![0.0f32; count * frame_dec * 6];
                let mut out_par = vec![0.0f32; count * frame_dec * 6];
                let mut smp_seq = vec![0usize; count];
                let mut smp_par = vec![0usize; count];

                for (p, pkt) in refs[..count].iter().enumerate() {
                    let dst = &mut out_seq[p * frame_dec * 6..(p + 1) * frame_dec * 6];
                    smp_seq[p] = dec_seq.decode(pkt, frame_dec, dst).unwrap();
                }
                dec_par
                    .decode_batch(&refs[..count], frame_dec, &mut out_par, &mut smp_par)
                    .unwrap();

                assert_eq!(smp_par, smp_seq, "mapping={mapping:?} count={count}");
                for i in 0..out_seq.len() {
                    assert_eq!(
                        out_par[i].to_bits(),
                        out_seq[i].to_bits(),
                        "mapping={mapping:?} count={count} sample={i}"
                    );
                }
            }
        }
    }

    #[cfg(feature = "std")]
    #[test]
    fn decode_batch_71_matches_sequential() {
        // Test both Vorbis/RFC 7845 7.1 ([0,6,1,2,3,4,5,7]) and WAV 7.1 ([0,1,6,7,2,3,4,5]),
        // including empty PLC packets, < 4 packets, and > CHUNK (256) packets.
        for mapping in [[0u8, 6, 1, 2, 3, 4, 5, 7], [0u8, 1, 6, 7, 2, 3, 4, 5]] {
            let mut enc = crate::multistream::MultistreamEncoder::new(
                SampleRate::Hz48000,
                8,
                5,
                3,
                &mapping,
                crate::Application::Audio,
            )
            .unwrap();
            enc.set_bitrate(crate::Bitrate::BitsPerSecond(core::num::NonZeroU32::new(256_000).unwrap()));
            let frame_enc = 960usize;
            let frame_dec = 320usize;
            let mut pcm_in = vec![0.0f32; frame_enc * 8];
            let mut pkts: Vec<Vec<u8>> = Vec::with_capacity(270);
            for p in 0..270usize {
                if p == 5 || p == 260 {
                    pkts.push(Vec::new());
                    continue;
                }
                for i in 0..frame_enc {
                    let t = (p * frame_enc + i) as f32 / 48_000.0;
                    for c in 0..8 {
                        pcm_in[i * 8 + c] = 0.12 * (2.0 * core::f32::consts::PI * (150.0 + c as f32 * 75.0) * t).sin();
                    }
                }
                let mut buf = vec![0u8; 4000];
                let len = enc.encode(&pcm_in, frame_enc, &mut buf).unwrap();
                buf.truncate(len);
                pkts.push(buf);
            }
            let refs: Vec<&[u8]> = pkts.iter().map(Vec::as_slice).collect();

            for &count in &[3usize, 16, 270] {
                let mut dec_seq = MultistreamDecoder::new(SampleRate::Hz16000, 8, 5, 3, &mapping).unwrap();
                let mut dec_par = MultistreamDecoder::new(SampleRate::Hz16000, 8, 5, 3, &mapping).unwrap();
                let mut out_seq = vec![0.0f32; count * frame_dec * 8];
                let mut out_par = vec![0.0f32; count * frame_dec * 8];
                let mut smp_seq = vec![0usize; count];
                let mut smp_par = vec![0usize; count];

                for (p, pkt) in refs[..count].iter().enumerate() {
                    let dst = &mut out_seq[p * frame_dec * 8..(p + 1) * frame_dec * 8];
                    smp_seq[p] = dec_seq.decode(pkt, frame_dec, dst).unwrap();
                }
                dec_par
                    .decode_batch(&refs[..count], frame_dec, &mut out_par, &mut smp_par)
                    .unwrap();

                assert_eq!(smp_par, smp_seq, "7.1 mapping={mapping:?} count={count}");
                for i in 0..out_seq.len() {
                    assert_eq!(
                        out_par[i].to_bits(),
                        out_seq[i].to_bits(),
                        "7.1 mapping={mapping:?} count={count} sample={i}"
                    );
                }
            }
        }
    }

    #[cfg(feature = "std")]
    #[test]
    fn decode_batch_preroll_converges_51_and_71() {
        for (ch, s, cs, mapping, bps) in [
            (6usize, 4usize, 2usize, [0u8, 4, 1, 2, 3, 5].as_slice(), 256_000u32),
            (8usize, 5usize, 3usize, [0u8, 6, 1, 2, 3, 4, 5, 7].as_slice(), 320_000u32),
        ] {
            let mut enc = crate::multistream::MultistreamEncoder::new(
                SampleRate::Hz48000,
                ch,
                s,
                cs,
                mapping,
                crate::Application::Audio,
            )
            .unwrap();
            enc.set_bitrate(crate::Bitrate::BitsPerSecond(core::num::NonZeroU32::new(bps).unwrap()));
            let frame_enc = 960usize;
            let frame_dec = 320usize;
            let count = 300usize;
            let mut pcm_in = vec![0.0f32; frame_enc * ch];
            let mut pkts: Vec<Vec<u8>> = Vec::with_capacity(count);
            for p in 0..count {
                for i in 0..frame_enc {
                    let t = (p * frame_enc + i) as f32 / 48_000.0;
                    for c in 0..ch {
                        pcm_in[i * ch + c] = 0.12 * (2.0 * core::f32::consts::PI * (160.0 + c as f32 * 85.0) * t).sin();
                    }
                }
                let mut buf = vec![0u8; 4000];
                let len = enc.encode(&pcm_in, frame_enc, &mut buf).unwrap();
                buf.truncate(len);
                pkts.push(buf);
            }
            let refs: Vec<&[u8]> = pkts.iter().map(Vec::as_slice).collect();

            let mut dec_seq = MultistreamDecoder::new(SampleRate::Hz16000, ch, s, cs, mapping).unwrap();
            let mut dec_pre = MultistreamDecoder::new(SampleRate::Hz16000, ch, s, cs, mapping).unwrap();
            let mut out_seq = vec![0.0f32; count * frame_dec * ch];
            let mut out_pre = vec![0.0f32; count * frame_dec * ch];
            let mut smp_seq = vec![0usize; count];
            let mut smp_pre = vec![0usize; count];

            for (p, pkt) in refs.iter().enumerate() {
                let dst = &mut out_seq[p * frame_dec * ch..(p + 1) * frame_dec * ch];
                smp_seq[p] = dec_seq.decode(pkt, frame_dec, dst).unwrap();
            }
            // threads=1 must be bit-exact with sequential decode.
            dec_pre
                .decode_batch_preroll(&refs, frame_dec, 8, 1, &mut out_pre, &mut smp_pre)
                .unwrap();
            assert_eq!(smp_pre, smp_seq);
            assert!(out_pre.iter().zip(&out_seq).all(|(a, b)| a.to_bits() == b.to_bits()));

            // threads=4 with 12-frame preroll: chunk 0 is bit-exact and overall SNR > 65 dB.
            dec_pre
                .decode_batch_preroll(&refs, frame_dec, 12, 4, &mut out_pre, &mut smp_pre)
                .unwrap();
            assert_eq!(smp_pre, smp_seq);
            let per = count.div_ceil(4);
            for i in 0..per * frame_dec * ch {
                assert_eq!(out_pre[i].to_bits(), out_seq[i].to_bits(), "ch={ch} chunk0 sample={i}");
            }
            let mut sig = 0.0f64;
            let mut err = 0.0f64;
            for (&a, &b) in out_seq.iter().zip(&out_pre) {
                sig += (a as f64) * (a as f64);
                let d = (a - b) as f64;
                err += d * d;
            }
            let snr = if err == 0.0 { f64::INFINITY } else { 10.0 * (sig / err).log10() };
            assert!(snr > 65.0, "ch={ch} preroll SNR too low: {snr:.1} dB");
            // Invalid length must return BadArg.
            assert!(dec_pre.decode_batch_preroll(&refs, frame_dec, 8, 2, &mut out_pre, &mut smp_pre[..1]).is_err());
        }
    }
}
