/*
 * vd_rkmpp.c — mpv video decoder driver for the Rockchip rkvdec MFT.
 *
 * This file is part of mpv.
 *
 * mpv is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * mpv is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with mpv.  If not, see <http://www.gnu.org/licenses/>.
 *
 * --
 *
 * Drives the rkvdec MFT (CLSID_RkmppH264/Hevc/Av1Decoder) via
 * IMFTransform. Output is system-memory NV12 (8-bit) or P010 (10-bit) —
 * no hwdec interop layer, the resulting mp_image is a plain SW frame.
 * The bit depth is whatever the MFT picks during output negotiation,
 * driven by the stream's profile.
 *
 * The MFT itself handles avcC→AnnexB and hvcC→AnnexB conversion when
 * MF_MT_MPEG_SEQUENCE_HEADER carries the codec extradata. For AV1 the
 * underlying dav1d picks up the OBU sequence header from the bitstream.
 *
 * The decoder follows the same send/receive pattern as vd_lavc and
 * reuses the lavc_process() pump in filters/f_decoder_wrapper.c.
 */

// COBJMACROS and INITGUID come from the build's command line (-D…).
#include <windows.h>
#include <initguid.h>
#include <mfapi.h>
#include <mferror.h>
#include <mfidl.h>
#include <mfobjects.h>
#include <mftransform.h>

// mingw-w64's mfapi.h does not provide C inlines for these — only C++.
// Pack/unpack the two UINT32s into the UINT64 attribute payload by hand.
// Matches the Windows SDK's inline definitions exactly.
static inline HRESULT mft_attr_set_size(IMFAttributes *a, REFGUID k,
                                        UINT32 w, UINT32 h) {
    return IMFAttributes_SetUINT64(a, k, ((UINT64)w << 32) | h);
}
static inline HRESULT mft_attr_set_ratio(IMFAttributes *a, REFGUID k,
                                         UINT32 n, UINT32 d) {
    return IMFAttributes_SetUINT64(a, k, ((UINT64)n << 32) | d);
}
static inline HRESULT mft_attr_get_size(IMFAttributes *a, REFGUID k,
                                        UINT32 *w, UINT32 *h) {
    UINT64 p = 0;
    HRESULT hr = IMFAttributes_GetUINT64(a, k, &p);
    if (FAILED(hr)) return hr;
    *w = (UINT32)(p >> 32);
    *h = (UINT32)(p & 0xFFFFFFFFu);
    return S_OK;
}

#include <libavcodec/avcodec.h>
#include <libavutil/error.h>

#include "common/av_common.h"
#include "common/codecs.h"
#include "common/common.h"
#include "common/msg.h"
#include "demux/packet.h"
#include "demux/stheader.h"
#include "filters/f_decoder_wrapper.h"
#include "filters/filter_internal.h"
#include "options/m_config.h"
#include "video/mp_image.h"

/* CLSIDs published by the rkvdec MFT. Must match
 * C:\Users\vibecoder\rkvdec\mft\dll\guids.h exactly. */
DEFINE_GUID(CLSID_RkmppH264Decoder,
    0x7ab3d2c0, 0x1e55, 0x4e3a, 0x8c, 0x7e, 0x9f, 0x1a, 0x4d, 0x2b, 0x00, 0x01);
DEFINE_GUID(CLSID_RkmppHevcDecoder,
    0x7ab3d2c0, 0x1e55, 0x4e3a, 0x8c, 0x7e, 0x9f, 0x1a, 0x4d, 0x2b, 0x00, 0x02);
DEFINE_GUID(CLSID_RkmppAv1Decoder,
    0x7ab3d2c0, 0x1e55, 0x4e3a, 0x8c, 0x7e, 0x9f, 0x1a, 0x4d, 0x2b, 0x00, 0x03);
DEFINE_GUID(CLSID_RkmppVp9Decoder,
    0x7ab3d2c0, 0x1e55, 0x4e3a, 0x8c, 0x7e, 0x9f, 0x1a, 0x4d, 0x2b, 0x00, 0x04);

// MFVideoFormat_VP90 (FourCC 'VP90'). mingw-w64's mfapi.h gates this on
// newer WIN32_WINNT levels, so define it locally to match the H264/HEVC
// pattern above.
DEFINE_GUID(MFVideoFormat_VP90_local,
    0x30395056, 0x0000, 0x0010, 0x80, 0x00, 0x00, 0xaa, 0x00, 0x38, 0x9b, 0x71);

// MFVideoFormat_P010 (FourCC 'P010'). mingw-w64's mfapi.h declares this only
// when WIN32_WINNT >= 0x0602; define it locally to stay independent of that.
DEFINE_GUID(MFVideoFormat_P010_local,
    0x30313050, 0x0000, 0x0010, 0x80, 0x00, 0x00, 0xaa, 0x00, 0x38, 0x9b, 0x71);
// MFVideoFormat_NV12 — same caveat, used to identify the negotiated subtype.
DEFINE_GUID(MFVideoFormat_NV12_local,
    0x3231564e, 0x0000, 0x0010, 0x80, 0x00, 0x00, 0xaa, 0x00, 0x38, 0x9b, 0x71);

struct rkmpp_ctx {
    struct mp_decoder public;
    struct mp_log *log;
    struct mp_codec_params *codec;
    struct lavc_state state;

    IMFTransform *mft;
    int width, height;
    int out_imgfmt;        // IMGFMT_NV12 (8-bit) or IMGFMT_P010 (10-bit)
    int out_bpp;           // bytes per luma sample: 1 for NV12, 2 for P010
    DWORD out_buf_size;
    bool draining;
    bool eof_signaled;
    bool co_initialized;   // we own the COM init refcount on this thread
    bool mf_started;       // we own a MFStartup refcount
};

// Inspect a negotiated output IMFMediaType, set ctx->out_imgfmt/out_bpp.
// Returns false if the MFT picked a subtype we don't know how to surface.
static bool resolve_output_format(struct rkmpp_ctx *ctx, IMFMediaType *t)
{
    GUID sub = {0};
    if (FAILED(IMFMediaType_GetGUID(t, &MF_MT_SUBTYPE, &sub))) {
        MP_ERR(ctx, "Output type has no MF_MT_SUBTYPE\n");
        return false;
    }
    if (IsEqualGUID(&sub, &MFVideoFormat_NV12_local)) {
        ctx->out_imgfmt = IMGFMT_NV12;
        ctx->out_bpp = 1;
        return true;
    }
    if (IsEqualGUID(&sub, &MFVideoFormat_P010_local)) {
        ctx->out_imgfmt = IMGFMT_P010;
        ctx->out_bpp = 2;
        return true;
    }
    MP_ERR(ctx, "Unsupported MFT output subtype "
                "{%08lx-%04x-%04x-...}\n",
           (unsigned long)sub.Data1, sub.Data2, sub.Data3);
    return false;
}

struct codec_map {
    const char *mpv_codec;        // mpv codec name ("h264", "hevc", "av1")
    const char *decoder_name;     // exposed --vd name ("rkmpp_h264", …)
    const GUID *clsid;            // MFT CLSID to CoCreateInstance
    const GUID *mf_subtype;       // MFVideoFormat_*
    const char *desc;
};

static const struct codec_map codec_table[] = {
    {"h264", "rkmpp_h264", &CLSID_RkmppH264Decoder, &MFVideoFormat_H264,
     "H.264 via Rockchip rkvdec MFT"},
    {"hevc", "rkmpp_hevc", &CLSID_RkmppHevcDecoder, &MFVideoFormat_HEVC,
     "HEVC via Rockchip rkvdec MFT"},
    {"av1",  "rkmpp_av1",  &CLSID_RkmppAv1Decoder,  &MFVideoFormat_AV1,
     "AV1 via Rockchip rkvdec MFT"},
    {"vp9",  "rkmpp_vp9",  &CLSID_RkmppVp9Decoder,  &MFVideoFormat_VP90_local,
     "VP9 via Rockchip rkvdec MFT"},
};

static const struct codec_map *match_codec(const char *decoder_or_codec)
{
    for (size_t i = 0; i < MP_ARRAY_SIZE(codec_table); i++) {
        if (strcmp(decoder_or_codec, codec_table[i].decoder_name) == 0 ||
            strcmp(decoder_or_codec, codec_table[i].mpv_codec) == 0)
            return &codec_table[i];
    }
    return NULL;
}

static void add_decoders(struct mp_decoder_list *list)
{
    for (size_t i = 0; i < MP_ARRAY_SIZE(codec_table); i++) {
        const struct codec_map *m = &codec_table[i];
        mp_add_decoder(list, m->mpv_codec, m->decoder_name, m->desc);
    }
}

/* ------------------------------------------------------------------ */

// Build the input IMFMediaType and call IMFTransform::SetInputType.
static bool setup_input(struct rkmpp_ctx *ctx, const struct codec_map *cm)
{
    IMFMediaType *t = NULL;
    HRESULT hr = MFCreateMediaType(&t);
    if (FAILED(hr))
        goto fail;

    hr = IMFMediaType_SetGUID(t, &MF_MT_MAJOR_TYPE, &MFMediaType_Video);
    if (FAILED(hr)) goto fail;
    hr = IMFMediaType_SetGUID(t, &MF_MT_SUBTYPE, cm->mf_subtype);
    if (FAILED(hr)) goto fail;

    int w = ctx->codec->disp_w > 0 ? ctx->codec->disp_w : 1920;
    int h = ctx->codec->disp_h > 0 ? ctx->codec->disp_h : 1080;
    hr = mft_attr_set_size((IMFAttributes *)t, &MF_MT_FRAME_SIZE,
                           (UINT32)w, (UINT32)h);
    if (FAILED(hr)) goto fail;

    if (ctx->codec->fps > 0) {
        UINT32 num = (UINT32)(ctx->codec->fps * 1000.0 + 0.5);
        hr = mft_attr_set_ratio((IMFAttributes *)t, &MF_MT_FRAME_RATE,
                                num, 1000);
        if (FAILED(hr)) goto fail;
    }

    // Pass avcC/hvcC if present. demux_lavf parks the video extradata
    // on lav_codecpar->extradata, not codec->extradata (which the lavf
    // demuxer only fills for subtitles). The MFT parses the blob and
    // falls back gracefully if it can't (raw AnnexB streams will land
    // here with NULL extradata everywhere).
    const unsigned char *ed = ctx->codec->extradata;
    int ed_size = ctx->codec->extradata_size;
    if ((!ed || ed_size <= 0) && ctx->codec->lav_codecpar &&
        ctx->codec->lav_codecpar->extradata_size > 0) {
        ed = ctx->codec->lav_codecpar->extradata;
        ed_size = ctx->codec->lav_codecpar->extradata_size;
    }
    if (ed && ed_size > 0) {
        hr = IMFMediaType_SetBlob(t, &MF_MT_MPEG_SEQUENCE_HEADER,
                                  ed, ed_size);
        if (FAILED(hr)) goto fail;
    }

    hr = IMFTransform_SetInputType(ctx->mft, 0, t, 0);
    if (FAILED(hr)) {
        MP_ERR(ctx, "SetInputType failed: 0x%08lx\n", (long)hr);
        goto fail;
    }
    ctx->width = w;
    ctx->height = h;
    IMFMediaType_Release(t);
    return true;

fail:
    if (t) IMFMediaType_Release(t);
    return false;
}

// Negotiate the output type. The MFT offers NV12 for 8-bit streams and
// P010 for 10-bit streams at the dimensions we pinned via SetInputType.
static bool setup_output(struct rkmpp_ctx *ctx)
{
    IMFMediaType *t = NULL;
    HRESULT hr = IMFTransform_GetOutputAvailableType(ctx->mft, 0, 0, &t);
    if (FAILED(hr)) {
        MP_ERR(ctx, "GetOutputAvailableType failed: 0x%08lx\n", (long)hr);
        return false;
    }
    if (!resolve_output_format(ctx, t)) {
        IMFMediaType_Release(t);
        return false;
    }
    hr = IMFTransform_SetOutputType(ctx->mft, 0, t, 0);
    IMFMediaType_Release(t);
    if (FAILED(hr)) {
        MP_ERR(ctx, "SetOutputType failed: 0x%08lx\n", (long)hr);
        return false;
    }

    MFT_OUTPUT_STREAM_INFO info = {0};
    hr = IMFTransform_GetOutputStreamInfo(ctx->mft, 0, &info);
    if (FAILED(hr)) {
        MP_ERR(ctx, "GetOutputStreamInfo failed: 0x%08lx\n", (long)hr);
        return false;
    }
    // 3/2 samples per pixel (Y + interleaved CbCr at 4:2:0), out_bpp bytes
    // per sample → NV12: w*h*3/2, P010: w*h*3.
    ctx->out_buf_size = info.cbSize > 0
        ? info.cbSize
        : (DWORD)(ctx->width * ctx->height * 3 / 2 * ctx->out_bpp);
    return true;
}

/* ------------------------------------------------------------------ */

// Wrap a pkt buffer as an IMFSample and feed it. Returns AVERROR(EAGAIN)
// if the MFT can't accept more input right now; 0 on success.
static int send_packet(struct mp_filter *f, struct demux_packet *pkt)
{
    struct rkmpp_ctx *ctx = f->priv;

    if (!pkt) {
        // EOF: ask MFT to drain remaining pictures.
        if (!ctx->draining) {
            IMFTransform_ProcessMessage(ctx->mft,
                                        MFT_MESSAGE_COMMAND_DRAIN, 0);
            ctx->draining = true;
        }
        return 0;
    }

    IMFSample *sample = NULL;
    IMFMediaBuffer *buf = NULL;
    HRESULT hr = MFCreateSample(&sample);
    if (FAILED(hr)) return AVERROR_EXTERNAL;

    hr = MFCreateMemoryBuffer((DWORD)pkt->len, &buf);
    if (FAILED(hr)) goto fail;

    BYTE *dst = NULL;
    hr = IMFMediaBuffer_Lock(buf, &dst, NULL, NULL);
    if (FAILED(hr)) goto fail;
    memcpy(dst, pkt->buffer, pkt->len);
    IMFMediaBuffer_Unlock(buf);
    IMFMediaBuffer_SetCurrentLength(buf, (DWORD)pkt->len);

    hr = IMFSample_AddBuffer(sample, buf);
    if (FAILED(hr)) goto fail;

    // PTS: mpv stores seconds (double), MF uses 100-ns ticks.
    if (pkt->pts != MP_NOPTS_VALUE)
        IMFSample_SetSampleTime(sample,
                                (LONGLONG)(pkt->pts * 10000000.0));
    if (pkt->duration > 0)
        IMFSample_SetSampleDuration(sample,
                                    (LONGLONG)(pkt->duration * 10000000.0));

    hr = IMFTransform_ProcessInput(ctx->mft, 0, sample, 0);
    if (hr == MF_E_NOTACCEPTING) {
        IMFMediaBuffer_Release(buf);
        IMFSample_Release(sample);
        return AVERROR(EAGAIN);
    }
    if (FAILED(hr)) {
        MP_WARN(ctx, "ProcessInput failed: 0x%08lx\n", (long)hr);
        goto fail;
    }

    IMFMediaBuffer_Release(buf);
    IMFSample_Release(sample);
    return 0;

fail:
    if (buf) IMFMediaBuffer_Release(buf);
    if (sample) IMFSample_Release(sample);
    return AVERROR_EXTERNAL;
}

// Zero-copy: hand the MFT's locked NV12 buffer to mpv as the backing
// store of an mp_image. The IMFMediaBuffer stays alive (and locked)
// until mp_image drops its last ref, then release_mft_buf cleans up.
//
// Saves a 12 MB memcpy per frame at 4K, which is the difference
// between hitting framerate and not on the RK3588.
struct mft_buf_ref {
    IMFMediaBuffer *buf;
};

static void release_mft_buf(void *opaque, uint8_t *data)
{
    struct mft_buf_ref *r = opaque;
    if (r->buf) {
        IMFMediaBuffer_Unlock(r->buf);
        IMFMediaBuffer_Release(r->buf);
    }
    talloc_free(r);
}

// mp_image_new_custom_ref takes a single-arg free callback.
static void release_mft_buf_arg(void *arg)
{
    release_mft_buf(arg, NULL);
}

static struct mp_image *sample_to_mpi(struct rkmpp_ctx *ctx, IMFSample *s)
{
    // MFT advertises SINGLE_SAMPLE_PER_BUFFER, so buffer index 0 is the
    // whole frame; ConvertToContiguousBuffer would just AddRef the same
    // ref. Skip the virtual call.
    IMFMediaBuffer *buf = NULL;
    if (FAILED(IMFSample_GetBufferByIndex(s, 0, &buf)))
        return NULL;

    BYTE *src = NULL;
    DWORD cur = 0;
    if (FAILED(IMFMediaBuffer_Lock(buf, &src, NULL, &cur))) {
        IMFMediaBuffer_Release(buf);
        return NULL;
    }

    struct mft_buf_ref *holder = talloc_zero(NULL, struct mft_buf_ref);
    holder->buf = buf;

    // mp_image_from_buffer rejects buffers smaller than mpv's padded
    // allocation size (it aligns height up to 32 for SIMD slack), so
    // for h=2160 it wants 12,533,760 B while the MFT hands us tight
    // 12,441,600 B. Build the mp_image by hand and attach an
    // AVBufferRef via mp_image_new_custom_ref — the trailing rows are
    // outside .h and never read.
    // out_bpp is 1 for NV12 (8-bit) and 2 for P010 (10-bit in 16-bit
    // containers); Y plane size and both strides scale linearly with it.
    const size_t stride = (size_t)ctx->width * ctx->out_bpp;
    struct mp_image tmpl = {0};
    mp_image_setfmt(&tmpl, ctx->out_imgfmt);
    mp_image_set_size(&tmpl, ctx->width, ctx->height);
    tmpl.planes[0] = src;
    tmpl.planes[1] = src + stride * (size_t)ctx->height;
    tmpl.stride[0] = (int)stride;
    tmpl.stride[1] = (int)stride;

    struct mp_image *mpi = mp_image_new_custom_ref(&tmpl, holder,
                                                   release_mft_buf_arg);
    if (!mpi) {
        MP_WARN(ctx, "mp_image_new_custom_ref failed for %dx%d\n",
                ctx->width, ctx->height);
        release_mft_buf(holder, src);
        return NULL;
    }

    LONGLONG t = 0;
    if (SUCCEEDED(IMFSample_GetSampleTime(s, &t)))
        mpi->pts = t / 10000000.0;
    else
        mpi->pts = MP_NOPTS_VALUE;
    // MFT pins MFNominalRange_16_235 in BuildOutputType.
    mpi->params.repr.levels = PL_COLOR_LEVELS_LIMITED;
    return mpi;
}

static int receive_frame(struct mp_filter *f, struct mp_frame *res)
{
    struct rkmpp_ctx *ctx = f->priv;

    if (ctx->eof_signaled)
        return AVERROR_EOF;

    // MFT advertises MFT_OUTPUT_STREAM_PROVIDES_SAMPLES, so pSample MUST
    // be NULL on input — the MFT allocates and returns its own sample.
    MFT_OUTPUT_DATA_BUFFER outb = {0};
    outb.dwStreamID = 0;
    outb.pSample = NULL;

    DWORD status = 0;
    HRESULT hr = IMFTransform_ProcessOutput(ctx->mft, 0, 1, &outb, &status);

    if (hr == MF_E_TRANSFORM_NEED_MORE_INPUT) {
        if (ctx->draining) {
            ctx->eof_signaled = true;
            return AVERROR_EOF;
        }
        return AVERROR(EAGAIN);
    }
    if (hr == MF_E_TRANSFORM_STREAM_CHANGE) {
        // Output type renegotiation requested (resolution or bit-depth
        // change). Re-read frame size AND subtype — a stream switch from
        // 8-bit to 10-bit (or vice versa) flips NV12 ↔ P010 here.
        IMFMediaType *nt = NULL;
        if (SUCCEEDED(IMFTransform_GetOutputAvailableType(ctx->mft, 0, 0, &nt))) {
            UINT32 nw = 0, nh = 0;
            mft_attr_get_size((IMFAttributes *)nt, &MF_MT_FRAME_SIZE,
                              &nw, &nh);
            ctx->width = (int)nw;
            ctx->height = (int)nh;
            resolve_output_format(ctx, nt);
            IMFTransform_SetOutputType(ctx->mft, 0, nt, 0);
            IMFMediaType_Release(nt);
            MFT_OUTPUT_STREAM_INFO info = {0};
            IMFTransform_GetOutputStreamInfo(ctx->mft, 0, &info);
            ctx->out_buf_size = info.cbSize > 0
                ? info.cbSize
                : (DWORD)(ctx->width * ctx->height * 3 / 2 * ctx->out_bpp);
        }
        return AVERROR(EAGAIN);
    }
    if (FAILED(hr)) {
        MP_WARN(ctx, "ProcessOutput failed: 0x%08lx\n", (long)hr);
        if (outb.pSample) IMFSample_Release(outb.pSample);
        if (outb.pEvents) IMFCollection_Release(outb.pEvents);
        return AVERROR_EXTERNAL;
    }

    IMFSample *got = outb.pSample;
    struct mp_image *mpi = got ? sample_to_mpi(ctx, got) : NULL;
    if (got) IMFSample_Release(got);
    if (outb.pEvents) IMFCollection_Release(outb.pEvents);

    if (!mpi) return AVERROR_EXTERNAL;
    *res = MAKE_FRAME(MP_FRAME_VIDEO, mpi);
    return 0;
}

/* ------------------------------------------------------------------ */

static void vd_rkmpp_process(struct mp_filter *vd)
{
    struct rkmpp_ctx *ctx = vd->priv;
    lavc_process(vd, &ctx->state, send_packet, receive_frame);
}

static void vd_rkmpp_reset(struct mp_filter *vd)
{
    struct rkmpp_ctx *ctx = vd->priv;
    if (ctx->mft) {
        IMFTransform_ProcessMessage(ctx->mft,
                                    MFT_MESSAGE_COMMAND_FLUSH, 0);
        IMFTransform_ProcessMessage(ctx->mft,
                                    MFT_MESSAGE_NOTIFY_BEGIN_STREAMING, 0);
    }
    ctx->state = (struct lavc_state){0};
    ctx->draining = false;
    ctx->eof_signaled = false;
}

static void vd_rkmpp_destroy(struct mp_filter *vd)
{
    struct rkmpp_ctx *ctx = vd->priv;
    if (ctx->mft) {
        IMFTransform_ProcessMessage(ctx->mft,
                                    MFT_MESSAGE_NOTIFY_END_STREAMING, 0);
        IMFTransform_Release(ctx->mft);
        ctx->mft = NULL;
    }
    if (ctx->mf_started) {
        MFShutdown();
        ctx->mf_started = false;
    }
    if (ctx->co_initialized) {
        CoUninitialize();
        ctx->co_initialized = false;
    }
}

static const struct mp_filter_info vd_rkmpp_filter = {
    .name = "vd_rkmpp",
    .priv_size = sizeof(struct rkmpp_ctx),
    .process = vd_rkmpp_process,
    .reset = vd_rkmpp_reset,
    .destroy = vd_rkmpp_destroy,
};

static struct mp_decoder *create(struct mp_filter *parent,
                                 struct mp_codec_params *codec,
                                 const char *decoder)
{
    const struct codec_map *cm = match_codec(decoder);
    if (!cm)
        return NULL;
    if (codec->codec && strcmp(codec->codec, cm->mpv_codec) != 0)
        return NULL;

    struct mp_filter *vd = mp_filter_create(parent, &vd_rkmpp_filter);
    if (!vd) return NULL;
    mp_filter_add_pin(vd, MP_PIN_IN, "in");
    mp_filter_add_pin(vd, MP_PIN_OUT, "out");
    vd->log = mp_log_new(vd, parent->log, NULL);

    struct rkmpp_ctx *ctx = vd->priv;
    ctx->log = vd->log;
    ctx->codec = codec;
    ctx->public.f = vd;

    HRESULT hr = CoInitializeEx(NULL, COINIT_MULTITHREADED);
    if (FAILED(hr) && hr != RPC_E_CHANGED_MODE) {
        MP_ERR(ctx, "CoInitializeEx failed: 0x%08lx\n", (long)hr);
        goto fail;
    }
    // RPC_E_CHANGED_MODE means COM was already initialized on this thread
    // in STA mode by someone else; we attach without incrementing the
    // refcount and must NOT call CoUninitialize in destroy.
    ctx->co_initialized = SUCCEEDED(hr);

    hr = MFStartup(MF_VERSION, MFSTARTUP_LITE);
    if (FAILED(hr)) {
        MP_ERR(ctx, "MFStartup failed: 0x%08lx\n", (long)hr);
        goto fail;
    }
    ctx->mf_started = true;

    hr = CoCreateInstance(cm->clsid, NULL, CLSCTX_INPROC_SERVER,
                          &IID_IMFTransform, (void **)&ctx->mft);
    if (FAILED(hr)) {
        MP_ERR(ctx, "CoCreateInstance for %s failed: 0x%08lx — is the "
                    "rkvdec MFT registered (regsvr32)?\n",
               cm->decoder_name, (long)hr);
        goto fail;
    }

    if (!setup_input(ctx, cm)) goto fail;
    if (!setup_output(ctx)) goto fail;

    IMFTransform_ProcessMessage(ctx->mft, MFT_MESSAGE_NOTIFY_BEGIN_STREAMING, 0);

    MP_VERBOSE(ctx, "rkmpp MFT initialized: %s, %dx%d\n",
               cm->decoder_name, ctx->width, ctx->height);
    return &ctx->public;

fail:
    talloc_free(vd);
    return NULL;
}

const struct mp_decoder_fns vd_rkmpp = {
    .create = create,
    .add_decoders = add_decoders,
};
