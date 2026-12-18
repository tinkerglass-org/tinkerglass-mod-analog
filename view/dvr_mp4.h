// SPDX-License-Identifier: GPL-3.0-or-later
/* Annex-B H.264 -> ISO BMFF (.mp4) muxer, ported from analog-n3 sdr/dvr_mp4.h (n3/openn3-port 0451979, TamairNV, GPL-3.0-or-later; combined under AGPLv3 section 13). Only the muxer and geometry constants are kept for the tinkerglass analog view DVR (NV12 comes from the view scaler directly). */
#ifndef ANALOG_VIEW_DVR_MP4_H
#define ANALOG_VIEW_DVR_MP4_H

typedef unsigned char dvr_u8;
typedef unsigned short dvr_u16;
typedef unsigned int dvr_u32;
typedef int dvr_s32;
typedef unsigned long long dvr_u64;

typedef struct {
    dvr_u32 offset;
    dvr_u32 size;
} dvr_idx_entry_t;
#define DVR_MP4_SYNC_BIT  0x80000000u
#define DVR_MP4_SIZE_MASK 0x7fffffffu

typedef struct {
    int  (*read_fn)(void *ctx, dvr_u8 *buf, dvr_u32 len);
    int  (*write_fn)(void *ctx, const dvr_u8 *buf, dvr_u32 len);
    int  (*seek_fn)(void *ctx, dvr_u32 off, int from_end);
    void  *ctx;
} dvr_mp4_io_t;

static inline void mp4_be16(dvr_u8 *p, dvr_u16 v)
{
    p[0] = (dvr_u8)(v >> 8);
    p[1] = (dvr_u8)(v & 0xffu);
}

static inline void mp4_be32(dvr_u8 *p, dvr_u32 v)
{
    p[0] = (dvr_u8)(v >> 24);
    p[1] = (dvr_u8)((v >> 16) & 0xffu);
    p[2] = (dvr_u8)((v >> 8) & 0xffu);
    p[3] = (dvr_u8)(v & 0xffu);
}

static inline void mp4_fourcc(dvr_u8 *p, char a, char b, char c, char d)
{
    p[0] = (dvr_u8)a; p[1] = (dvr_u8)b; p[2] = (dvr_u8)c; p[3] = (dvr_u8)d;
}

static inline void mp4_zero(dvr_u8 *p, dvr_u32 n)
{
    for (dvr_u32 i = 0u; i < n; i++) p[i] = 0u;
}

static inline void mp4_copy(dvr_u8 *dst, const dvr_u8 *src, dvr_u32 n)
{
    for (dvr_u32 i = 0u; i < n; i++) dst[i] = src[i];
}

/* Buffered writer for small MP4 header / moov atoms */
typedef struct {
    const dvr_mp4_io_t *io;
    dvr_u8  buf[4096];
    dvr_u32 pos;
    int     err;
} mp4_wbuf_t;

static void mp4_wflush(mp4_wbuf_t *wb)
{
    if (wb->pos > 0u && !wb->err) {
        if (wb->io->write_fn(wb->io->ctx, wb->buf, wb->pos) != (int)wb->pos) wb->err = 1;
    }
    wb->pos = 0u;
}

static void mp4_wbytes(mp4_wbuf_t *wb, const dvr_u8 *src, dvr_u32 len)
{
    if (wb->err || len == 0u) return;
    if (len >= sizeof(wb->buf)) {
        mp4_wflush(wb);
        if (!wb->err && wb->io->write_fn(wb->io->ctx, src, len) != (int)len) wb->err = 1;
        return;
    }
    if (wb->pos + len > sizeof(wb->buf)) mp4_wflush(wb);
    if (!wb->err) {
        mp4_copy(wb->buf + wb->pos, src, len);
        wb->pos += len;
    }
}

static void mp4_wu32(mp4_wbuf_t *wb, dvr_u32 v)
{
    dvr_u8 b[4];
    mp4_be32(b, v);
    mp4_wbytes(wb, b, 4u);
}

static void mp4_wbox(mp4_wbuf_t *wb, dvr_u32 sz, char a, char b, char c, char d)
{
    dvr_u8 h[8];
    mp4_be32(h, sz);
    mp4_fourcc(h + 4, a, b, c, d);
    mp4_wbytes(wb, h, 8u);
}

/* Mux an Annex-B H.264 stream (from io_in) into a standard ISO BMFF .mp4 (to io_out).
 * Caller supplies work_buf (>= 65536 B, e.g. g_dvr_jpg) and idx[max_frames] (e.g. g_dvr_idx).
 * Returns number of video frames muxed (> 0 on success, 0 on error). */
static dvr_u32 dvr_mux_h264_to_mp4_vfr(const dvr_mp4_io_t *io_in, const dvr_mp4_io_t *io_out,
                                       dvr_u32 width, dvr_u32 height, dvr_u32 fps,
                                       const dvr_u16 *dt_ms, dvr_u32 dt_cnt,
                                       dvr_u8 *nal_buf, dvr_u32 nal_cap,
                                       dvr_idx_entry_t *idx, dvr_u32 max_frames)
{
    if (fps < 10u) fps = 30u;
    if (fps > 120u) fps = 60u;

    /* 1. Write 24-byte ftyp + 8-byte mdat header placeholder (mdat payload starts at offset 32) */
    mp4_wbuf_t wb;
    wb.io = io_out; wb.pos = 0u; wb.err = 0;
    {
        dvr_u8 ftyp[24];
        mp4_be32(ftyp + 0, 24u);
        mp4_fourcc(ftyp + 4, 'f','t','y','p');
        mp4_fourcc(ftyp + 8, 'i','s','o','m');
        mp4_be32(ftyp + 12, 0x00000200u);
        mp4_fourcc(ftyp + 16, 'i','s','o','m');
        mp4_fourcc(ftyp + 20, 'a','v','c','1');
        mp4_wbytes(&wb, ftyp, 24u);
        mp4_wbox(&wb, 8u, 'm','d','a','t');
    }
    dvr_u32 mdat_off = 32u;

    /* 2. Stream-parse Annex-B NAL units into nal_buf, capture SPS/PPS, emit AVCC frames into mdat */
    dvr_u8 sps[128], pps[128];
    dvr_u32 sps_len = 0u, pps_len = 0u;
    dvr_u32 nframes = 0u, nsync = 0u;

    dvr_u8 rbuf[8192];
    dvr_u32 rpos = 0u, rlen = 0u;
    dvr_u32 nal_len = 0u;
    int in_nal = 0;
    dvr_u32 zcnt = 0u;
    int eof = 0;

    for (;;) {
        if (rpos >= rlen) {
            int n = io_in->read_fn(io_in->ctx, rbuf, (dvr_u32)sizeof(rbuf));
            if (n < 0) return 0u;
            if (n == 0) { eof = 1; }
            else { rlen = (dvr_u32)n; rpos = 0u; }
        }
        int flush_nal = 0;
        if (eof) {
            if (in_nal && nal_len > 0u) flush_nal = 1;
        } else {
            dvr_u8 b = rbuf[rpos++];
            if (b == 0u) {
                /* Defer zeros until we know whether they belong to the start code. */
                if (zcnt < 0xffffffffu) zcnt++;
            } else if (b == 1u && zcnt >= 2u) {
                flush_nal = in_nal;
                in_nal = 1;
                zcnt = 0u;
            } else {
                if (in_nal) {
                    if (zcnt >= nal_cap - nal_len) return 0u;
                    for (dvr_u32 i = 0; i < zcnt; i++) nal_buf[nal_len++] = 0u;
                    nal_buf[nal_len++] = b;
                }
                zcnt = 0u;
            }
        }

        if (flush_nal && nal_len > 0u) {
            /* Strip trailing zero padding bytes before start code */
            while (nal_len > 0u && nal_buf[nal_len - 1u] == 0u) nal_len--;
            if (nal_len > 0u) {
                dvr_u8 nt = nal_buf[0] & 0x1fu;
                if (nt == 7u && sps_len == 0u && nal_len <= sizeof(sps)) {
                    mp4_copy(sps, nal_buf, nal_len);
                    sps_len = nal_len;
                } else if (nt == 8u && pps_len == 0u && nal_len <= sizeof(pps)) {
                    mp4_copy(pps, nal_buf, nal_len);
                    pps_len = nal_len;
                } else if (nt == 5u || nt == 1u) {
                    /* Progressive AVC, slices in raster order. first_mb_in_slice is the
                     * first ue(v) after the NAL header. Its code starts with 1 only for
                     * zero. A frame owns one MP4 sample, but each slice keeps its own
                     * AVCC length prefix. This does not handle field pictures or FMO. */
                    if (nal_len < 2u || nal_len > DVR_MP4_SIZE_MASK - 4u) return 0u;
                    const dvr_u32 bytes = 4u + nal_len;
                    const dvr_u32 sync = nt == 5u ? DVR_MP4_SYNC_BIT : 0u;
                    if (bytes > 0xffffffffu - mdat_off) return 0u;
                    if (nal_buf[1] & 0x80u) {
                        if (nframes >= max_frames) return 0u;
                        idx[nframes].offset = mdat_off;
                        idx[nframes].size = sync;
                        if (sync) nsync++;
                        nframes++;
                    } else if (!nframes || (idx[nframes - 1u].size & DVR_MP4_SYNC_BIT) != sync) {
                        return 0u; /* orphan continuation or mismatched picture */
                    }
                    dvr_idx_entry_t *sample = &idx[nframes - 1u];
                    if (bytes > DVR_MP4_SIZE_MASK - (sample->size & DVR_MP4_SIZE_MASK)) return 0u;
                    mp4_wu32(&wb, nal_len);
                    mp4_wbytes(&wb, nal_buf, nal_len);
                    sample->size += bytes;
                    mdat_off += bytes;
                }
            }
            nal_len = 0u;
        }
        if (eof) break;
    }

    mp4_wflush(&wb);
    if (wb.err || nframes == 0u || sps_len < 4u || pps_len == 0u) return 0u;

    /* 3. Patch mdat box size at file offset 24, then seek to EOF to append moov */
    dvr_u32 mdat_box_sz = mdat_off - 24u;
    {
        dvr_u8 szb[4];
        mp4_be32(szb, mdat_box_sz);
        if (io_out->seek_fn(io_out->ctx, 24u, 0) != 0) return 0u;
        if (io_out->write_fn(io_out->ctx, szb, 4u) != 4) return 0u;
        if (io_out->seek_fn(io_out->ctx, 0u, 1) != 0) return 0u;
    }

    /* 4. Exact bottom-up box sizes for moov */
    int use_vfr = (dt_ms != 0 && dt_cnt > 0u);
    dvr_u32 def_dt = (fps > 0u) ? ((1000u + (fps >> 1)) / fps) : 17u;
    if (def_dt < 1u) def_dt = 1u;
    dvr_u32 timescale = use_vfr ? 1000u : fps;
    dvr_u32 total_dur = nframes;
    dvr_u32 stts_cnt  = 1u;
    if (use_vfr) {
        total_dur = 0u;
        stts_cnt = 0u;
        dvr_u32 prev_d = 0xffffffffu;
        for (dvr_u32 i = 0u; i < nframes; i++) {
            dvr_u32 d = (i < dt_cnt && dt_ms[i] > 0u) ? (dvr_u32)dt_ms[i] : def_dt;
            total_dur += d;
            if (d != prev_d) { stts_cnt++; prev_d = d; }
        }
        if (stts_cnt == 0u) stts_cnt = 1u;
    }

    dvr_u32 avcc_sz = 8u + 6u + 2u + sps_len + 1u + 2u + pps_len;
    dvr_u32 avc1_sz = 8u + 78u + avcc_sz;
    dvr_u32 stsd_sz = 16u + avc1_sz;
    dvr_u32 stts_sz = 16u + stts_cnt * 8u;
    dvr_u32 stss_sz = (nsync > 0u) ? (16u + nsync * 4u) : 0u;
    dvr_u32 stsc_sz = 16u + 12u;
    dvr_u32 stsz_sz = 20u + nframes * 4u;
    dvr_u32 stco_sz = 16u + nframes * 4u;
    dvr_u32 stbl_sz = 8u + stsd_sz + stts_sz + stss_sz + stsc_sz + stsz_sz + stco_sz;
    dvr_u32 dinf_sz = 8u + 16u + 12u; /* dinf(dref(url )) */
    dvr_u32 vmhd_sz = 20u;
    dvr_u32 minf_sz = 8u + vmhd_sz + dinf_sz + stbl_sz;
    dvr_u32 mdhd_sz = 32u;
    dvr_u32 hdlr_sz = 32u + 13u; /* "VideoHandler\0" */
    dvr_u32 mdia_sz = 8u + mdhd_sz + hdlr_sz + minf_sz;
    dvr_u32 tkhd_sz = 92u;
    dvr_u32 trak_sz = 8u + tkhd_sz + mdia_sz;
    dvr_u32 mvhd_sz = 108u;
    dvr_u32 moov_sz = 8u + mvhd_sz + trak_sz;

    /* moov */
    mp4_wbox(&wb, moov_sz, 'm','o','o','v');

    /* mvhd (version 0) */
    {
        dvr_u8 b[108];
        mp4_zero(b, sizeof(b));
        mp4_be32(b + 0, mvhd_sz);
        mp4_fourcc(b + 4, 'm','v','h','d');
        mp4_be32(b + 20, timescale);
        mp4_be32(b + 24, total_dur);
        mp4_be32(b + 28, 0x00010000u); /* rate 1.0 */
        mp4_be16(b + 32, 0x0100u);     /* volume 1.0 */
        mp4_be32(b + 44, 0x00010000u); /* unity matrix */
        mp4_be32(b + 60, 0x00010000u);
        mp4_be32(b + 76, 0x40000000u);
        mp4_be32(b + 104, 2u);         /* next_track_id */
        mp4_wbytes(&wb, b, sizeof(b));
    }

    /* trak */
    mp4_wbox(&wb, trak_sz, 't','r','a','k');

    /* tkhd (version 0, flags=3: track_enabled | track_in_movie) */
    {
        dvr_u8 b[92];
        mp4_zero(b, sizeof(b));
        mp4_be32(b + 0, tkhd_sz);
        mp4_fourcc(b + 4, 't','k','h','d');
        mp4_be32(b + 8, 0x00000003u);
        mp4_be32(b + 20, 1u);          /* track_id */
        mp4_be32(b + 28, total_dur);   /* duration in mvhd timescale */
        mp4_be32(b + 48, 0x00010000u); /* unity matrix */
        mp4_be32(b + 64, 0x00010000u);
        mp4_be32(b + 80, 0x40000000u);
        mp4_be32(b + 84, width << 16);
        mp4_be32(b + 88, height << 16);
        mp4_wbytes(&wb, b, sizeof(b));
    }

    /* mdia */
    mp4_wbox(&wb, mdia_sz, 'm','d','i','a');

    /* mdhd */
    {
        dvr_u8 b[32];
        mp4_zero(b, sizeof(b));
        mp4_be32(b + 0, mdhd_sz);
        mp4_fourcc(b + 4, 'm','d','h','d');
        mp4_be32(b + 20, timescale);
        mp4_be32(b + 24, total_dur);
        mp4_be16(b + 28, 0x55c4u); /* "und" */
        mp4_wbytes(&wb, b, sizeof(b));
    }

    /* hdlr */
    {
        dvr_u8 b[45];
        mp4_zero(b, sizeof(b));
        mp4_be32(b + 0, hdlr_sz);
        mp4_fourcc(b + 4, 'h','d','l','r');
        mp4_fourcc(b + 16, 'v','i','d','e');
        static const char vn[13] = "VideoHandler";
        for (int i = 0; i < 13; i++) b[32 + i] = (dvr_u8)vn[i];
        mp4_wbytes(&wb, b, sizeof(b));
    }

    /* minf */
    mp4_wbox(&wb, minf_sz, 'm','i','n','f');

    /* vmhd */
    {
        dvr_u8 b[20];
        mp4_zero(b, sizeof(b));
        mp4_be32(b + 0, vmhd_sz);
        mp4_fourcc(b + 4, 'v','m','h','d');
        mp4_be32(b + 8, 1u); /* flags=1 */
        mp4_wbytes(&wb, b, sizeof(b));
    }

    /* dinf -> dref -> url */
    {
        dvr_u8 b[36];
        mp4_zero(b, sizeof(b));
        mp4_be32(b + 0, dinf_sz);  mp4_fourcc(b + 4, 'd','i','n','f');
        mp4_be32(b + 8, 28u);      mp4_fourcc(b + 12, 'd','r','e','f');
        mp4_be32(b + 20, 1u);      /* entry_count */
        mp4_be32(b + 24, 12u);     mp4_fourcc(b + 28, 'u','r','l',' ');
        mp4_be32(b + 32, 1u);      /* self-contained */
        mp4_wbytes(&wb, b, sizeof(b));
    }

    /* stbl */
    mp4_wbox(&wb, stbl_sz, 's','t','b','l');

    /* stsd -> avc1 -> avcC */
    mp4_wbox(&wb, stsd_sz, 's','t','s','d');
    mp4_wu32(&wb, 0u);
    mp4_wu32(&wb, 1u);
    {
        dvr_u8 b[86];
        mp4_zero(b, sizeof(b));
        mp4_be32(b + 0, avc1_sz);
        mp4_fourcc(b + 4, 'a','v','c','1');
        mp4_be16(b + 14, 1u);          /* data_reference_index */
        mp4_be16(b + 32, (dvr_u16)width);
        mp4_be16(b + 34, (dvr_u16)height);
        mp4_be32(b + 36, 0x00480000u); /* 72 dpi */
        mp4_be32(b + 40, 0x00480000u);
        mp4_be16(b + 48, 1u);          /* frame_count */
        mp4_be16(b + 82, 0x0018u);     /* depth 24 */
        mp4_be16(b + 84, 0xffffu);     /* pre_defined -1 */
        mp4_wbytes(&wb, b, sizeof(b));
    }
    {
        dvr_u8 ah[17];
        mp4_be32(ah + 0, avcc_sz);
        mp4_fourcc(ah + 4, 'a','v','c','C');
        ah[8]  = 1u;      /* configurationVersion */
        ah[9]  = sps[1];  /* AVCProfileIndication */
        ah[10] = sps[2];  /* profile_compatibility */
        ah[11] = sps[3];  /* AVCLevelIndication */
        ah[12] = 0xffu;   /* 4-byte NAL length prefix */
        ah[13] = 0xe1u;   /* 1 SPS */
        mp4_be16(ah + 14, (dvr_u16)sps_len);
        mp4_wbytes(&wb, ah, 16u);
        mp4_wbytes(&wb, sps, sps_len);
        dvr_u8 ph[3];
        ph[0] = 1u;       /* 1 PPS */
        mp4_be16(ph + 1, (dvr_u16)pps_len);
        mp4_wbytes(&wb, ph, 3u);
        mp4_wbytes(&wb, pps, pps_len);
    }

    /* stts (RLE per-frame VFR deltas when dt_ms provided, else constant 1/fps) */
    mp4_wbox(&wb, stts_sz, 's','t','t','s');
    mp4_wu32(&wb, 0u);
    mp4_wu32(&wb, stts_cnt);
    if (use_vfr) {
        dvr_u32 run_d = (0u < dt_cnt && dt_ms[0] > 0u) ? (dvr_u32)dt_ms[0] : def_dt;
        dvr_u32 run_n = 1u;
        for (dvr_u32 i = 1u; i < nframes; i++) {
            dvr_u32 d = (i < dt_cnt && dt_ms[i] > 0u) ? (dvr_u32)dt_ms[i] : def_dt;
            if (d == run_d) {
                run_n++;
            } else {
                mp4_wu32(&wb, run_n);
                mp4_wu32(&wb, run_d);
                run_d = d;
                run_n = 1u;
            }
        }
        mp4_wu32(&wb, run_n);
        mp4_wu32(&wb, run_d);
    } else {
        mp4_wu32(&wb, nframes);
        mp4_wu32(&wb, 1u);
    }

    /* stss (keyframes) */
    if (nsync > 0u) {
        mp4_wbox(&wb, stss_sz, 's','t','s','s');
        mp4_wu32(&wb, 0u);
        mp4_wu32(&wb, nsync);
        for (dvr_u32 i = 0u; i < nframes; i++) {
            if (idx[i].size & DVR_MP4_SYNC_BIT) mp4_wu32(&wb, i + 1u);
        }
    }

    /* stsc */
    mp4_wbox(&wb, stsc_sz, 's','t','s','c');
    mp4_wu32(&wb, 0u);
    mp4_wu32(&wb, 1u);
    mp4_wu32(&wb, 1u);
    mp4_wu32(&wb, 1u);
    mp4_wu32(&wb, 1u);

    /* stsz */
    mp4_wbox(&wb, stsz_sz, 's','t','s','z');
    mp4_wu32(&wb, 0u);
    mp4_wu32(&wb, 0u);
    mp4_wu32(&wb, nframes);
    for (dvr_u32 i = 0u; i < nframes; i++) mp4_wu32(&wb, idx[i].size & DVR_MP4_SIZE_MASK);

    /* stco */
    mp4_wbox(&wb, stco_sz, 's','t','c','o');
    mp4_wu32(&wb, 0u);
    mp4_wu32(&wb, nframes);
    for (dvr_u32 i = 0u; i < nframes; i++) mp4_wu32(&wb, idx[i].offset);

    mp4_wflush(&wb);
    return wb.err ? 0u : nframes;
}

static inline dvr_u32 dvr_mux_h264_to_mp4(const dvr_mp4_io_t *io_in, const dvr_mp4_io_t *io_out,
                                          dvr_u32 width, dvr_u32 height, dvr_u32 fps,
                                          dvr_u8 *nal_buf, dvr_u32 nal_cap,
                                          dvr_idx_entry_t *idx, dvr_u32 max_frames)
{
    return dvr_mux_h264_to_mp4_vfr(io_in, io_out, width, height, fps, 0, 0u,
                                   nal_buf, nal_cap, idx, max_frames);
}

#endif /* ANALOG_VIEW_DVR_MP4_H */
