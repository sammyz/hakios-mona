/*
 * imsrtp_daemon: userspace VoLTE RTP media bridge for HakiOS on mona.
 *
 * Reads session lifecycle events from /dev/hakios-imsrtp (INIT, CONFIG, START,
 * STOP, UNINIT, DTMF). When a call starts, enables the kernel pdp_ip1 UDP
 * tap/inject route via ioctl(HAKIOS_IMSRTP_SET_ROUTE) on /dev/hakios-imsrtp-data.
 *
 * RX thread: reads raw UDP RTP packets from /dev/hakios-imsrtp-data, strips the
 *            RTP header, decodes EVS (3GPP TS 26.443) / PCMU / PCMA to 16-bit
 *            PCM, upsamples to 48 kHz stereo, and plays via CoreAudio AudioQueue
 *            (with /var/tmp/imsrtp-direct or fallback direct /dev/hakios-audio).
 * TX thread: paced every 20 ms, captures PCM from AudioQueue input if available
 *            (else silence), encodes EVS 13.2 kbps / PCMU / PCMA, wraps in RTP,
 *            and writes to /dev/hakios-imsrtp-data.
 *
 * Privacy: logs only session_id, codec, rate, pt, packet counts, payload lengths,
 *          and RMS levels -- never phone numbers, IMEI, IMSI, or IP addresses.
 */
#import <AVFoundation/AVFoundation.h>
#import <AudioToolbox/AudioToolbox.h>
#import <Foundation/Foundation.h>
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "hakios_call_route.h"
#include "hakios_imsrtp_abi.h"
#include "hakios.audio.h"

/* 3GPP TS 26.443 EVS floating-point reference library headers */
#include "options.h"
#include "cnst.h"
#include "prot.h"
#include "rom_com.h"
#include "EvsRXlib.h"

#define LOG_PATH         "/var/tmp/imsrtp.log"
#define PID_PATH         "/var/tmp/imsrtp.pid"
#define AQ_FLAG_PATH     "/var/tmp/imsrtp-aq"
#define SPEAKER_FLAG_PATH "/var/tmp/imsrtp-speaker"
#define MIC_DEVICE       "/dev/hakios-mic"

#define OUT_RATE         48000
#define OUT_CH           2
#define OUT_FRAME_MS     20
#define OUT_FRAMES_20MS  (OUT_RATE / 50) /* 960 stereo frames */
#define AQ_NUM_BUFS      6
#define AQ_IN_NUM_BUFS   6

#define CODEC_PCMU       0
#define CODEC_PCMA       1
#define CODEC_AMR_NB     7
#define CODEC_AMR_WB     8
#define CODEC_EVS        13

#define PCM_RING_CAP     (OUT_RATE * 2) /* 2 seconds of stereo int16 samples (48k frames) */
#define MIC_RING_CAP     16000          /* 1 second of 16k mono int16 samples */

static FILE *g_log;
static pthread_mutex_t g_log_mu = PTHREAD_MUTEX_INITIALIZER;
static volatile sig_atomic_t g_quit;

static void
dlog(const char *fmt, ...)
{
    pthread_mutex_lock(&g_log_mu);
    if (!g_log) {
        g_log = fopen(LOG_PATH, "a");
        if (g_log) setvbuf(g_log, NULL, _IOLBF, 0);
    }
    if (g_log) {
        time_t now = time(NULL);
        struct tm tm;
        char ts[16];
        strftime(ts, sizeof(ts), "%H:%M:%S", localtime_r(&now, &tm));
        fprintf(g_log, "%s imsrtp: ", ts);
        va_list ap;
        va_start(ap, fmt);
        vfprintf(g_log, fmt, ap);
        va_end(ap);
        fprintf(g_log, "\n");
        fflush(g_log);
    }
    pthread_mutex_unlock(&g_log_mu);
}

/* ---- G.711 helpers ---- */
static int16_t
ulaw_decode(uint8_t u)
{
    u = (uint8_t)~u;
    int t = ((u & 0x0f) << 3) + 0x84;
    t <<= ((unsigned)u & 0x70) >> 4;
    return (int16_t)((u & 0x80) ? (0x84 - t) : (t - 0x84));
}

static int16_t
alaw_decode(uint8_t a)
{
    a ^= 0x55;
    int t = (a & 0x0f) << 4;
    int seg = ((unsigned)a & 0x70) >> 4;
    switch (seg) {
        case 0: t += 8; break;
        case 1: t += 0x108; break;
        default: t += 0x108; t <<= seg - 1; break;
    }
    return (int16_t)((a & 0x80) ? t : -t);
}

static uint8_t
ulaw_encode(int16_t s)
{
    int sign = (s >> 8) & 0x80;
    if (sign) s = (int16_t)-s;
    if (s > 32635) s = 32635;
    s = (int16_t)(s + 0x84);
    int exp = 7;
    for (int mask = 0x4000; (s & mask) == 0 && exp > 0; exp--, mask >>= 1) {}
    int mant = (s >> (exp + 3)) & 0x0f;
    return (uint8_t)~(sign | (exp << 4) | mant);
}

static uint8_t
alaw_encode(int16_t s)
{
    int sign = (~s >> 8) & 0x80;
    if (!sign) s = (int16_t)-s;
    if (s > 32767) s = 32767;
    int comp;
    if (s >= 256) {
        int exp = 7;
        for (int mask = 0x4000; (s & mask) == 0 && exp > 1; exp--, mask >>= 1) {}
        int mant = (s >> (exp + 3)) & 0x0f;
        comp = (exp << 4) | mant;
    } else {
        comp = s >> 4;
    }
    return (uint8_t)(comp ^ (sign ^ 0x55));
}

/* ---- Simple stereo PCM ring for AudioQueue output ---- */
static pthread_mutex_t g_out_mu = PTHREAD_MUTEX_INITIALIZER;
static int16_t g_out_ring[PCM_RING_CAP];
static uint32_t g_out_r, g_out_w, g_out_n;

static void
out_ring_reset(void)
{
    pthread_mutex_lock(&g_out_mu);
    g_out_r = g_out_w = g_out_n = 0;
    pthread_mutex_unlock(&g_out_mu);
}

static void
out_ring_push_stereo(const int16_t *stereo, uint32_t frames)
{
    uint32_t samples = frames * 2u;
    pthread_mutex_lock(&g_out_mu);
    for (uint32_t i = 0; i < samples; i++) {
        if (g_out_n == PCM_RING_CAP) {
            g_out_r = (g_out_r + 1u) % PCM_RING_CAP;
            g_out_n--;
        }
        g_out_ring[g_out_w] = stereo[i];
        g_out_w = (g_out_w + 1u) % PCM_RING_CAP;
        g_out_n++;
    }
    pthread_mutex_unlock(&g_out_mu);
}

static uint32_t
out_ring_pop_stereo(int16_t *dst, uint32_t frames)
{
    uint32_t want = frames * 2u;
    pthread_mutex_lock(&g_out_mu);
    uint32_t got = (g_out_n < want) ? g_out_n : want;
    got &= ~1u;
    for (uint32_t i = 0; i < got; i++) {
        dst[i] = g_out_ring[g_out_r];
        g_out_r = (g_out_r + 1u) % PCM_RING_CAP;
    }
    g_out_n -= got;
    pthread_mutex_unlock(&g_out_mu);
    if (got < want) {
        memset(dst + got, 0, (want - got) * sizeof(int16_t));
    }
    return got / 2u;
}

/* ---- Simple mono PCM ring for AudioQueue mic input ---- */
static pthread_mutex_t g_in_mu = PTHREAD_MUTEX_INITIALIZER;
static int16_t g_in_ring[MIC_RING_CAP];
static uint32_t g_in_r, g_in_w, g_in_n;

static void
in_ring_reset(void)
{
    pthread_mutex_lock(&g_in_mu);
    g_in_r = g_in_w = g_in_n = 0;
    pthread_mutex_unlock(&g_in_mu);
}

static void
in_ring_push(const int16_t *mono, uint32_t n)
{
    pthread_mutex_lock(&g_in_mu);
    for (uint32_t i = 0; i < n; i++) {
        if (g_in_n == MIC_RING_CAP) {
            g_in_r = (g_in_r + 1u) % MIC_RING_CAP;
            g_in_n--;
        }
        g_in_ring[g_in_w] = mono[i];
        g_in_w = (g_in_w + 1u) % MIC_RING_CAP;
        g_in_n++;
    }
    pthread_mutex_unlock(&g_in_mu);
}

static bool
in_ring_pop(int16_t *dst, uint32_t n)
{
    pthread_mutex_lock(&g_in_mu);
    if (g_in_n < n) {
        pthread_mutex_unlock(&g_in_mu);
        memset(dst, 0, n * sizeof(int16_t));
        return false;
    }
    for (uint32_t i = 0; i < n; i++) {
        dst[i] = g_in_ring[g_in_r];
        g_in_r = (g_in_r + 1u) % MIC_RING_CAP;
    }
    g_in_n -= n;
    pthread_mutex_unlock(&g_in_mu);
    return true;
}

/* ---- Call session state ---- */
struct call_ctx {
    int data_fd;
    int audio_fd;
    int mic_fd;
    bool use_direct;
    bool speaker_mode;
    volatile uint32_t duck_until_ms; /* the other side speaks until then (speaker only) */
    volatile bool running;
    struct hakios_imsrtp_event cfg;

    AudioQueueRef aq_out;
    AudioQueueBufferRef aq_out_bufs[AQ_NUM_BUFS];
    AudioQueueRef aq_in;
    AudioQueueBufferRef aq_in_bufs[AQ_IN_NUM_BUFS];

    pthread_t rx_tid;
    pthread_t play_tid;
    pthread_t mic_tid;
    pthread_t tx_tid;
    bool rx_started;
    bool play_started;
    bool mic_started;
    bool tx_started;

    /* EVS Jitter Buffer Manager (JBM) state */
    pthread_mutex_t evs_mu;
    Decoder_State *evs_dec_st;
    EVS_RX_HANDLE evs_rx;
    volatile bool evs_rx_has_pkt;
    uint32_t call_start_ms;

    /* Stats */
    uint32_t rx_pkts;
    uint32_t rx_decoded;
    uint32_t rx_decode_fail;
    uint32_t rx_dtmf;
    uint32_t rx_other_pt;
    uint32_t play_frames;
    uint32_t tx_pkts;
    uint32_t tx_err;
    double   rx_rms_acc;
    uint32_t rx_rms_cnt;
    int      rx_peak;
    double   mic_rms_acc;
    uint32_t mic_rms_cnt;
    int      mic_peak;
    uint32_t direct_writes;
    uint32_t tx_mic_frames;
};

static uint32_t
monotonic_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000ull + (uint64_t)ts.tv_nsec / 1000000ull);
}

static void
aq_out_cb(void *ctx, AudioQueueRef aq, AudioQueueBufferRef buf)
{
    (void)ctx;
    int16_t *dst = (int16_t *)buf->mAudioData;
    out_ring_pop_stereo(dst, OUT_FRAMES_20MS);
    buf->mAudioDataByteSize = OUT_FRAMES_20MS * OUT_CH * sizeof(int16_t);
    AudioQueueEnqueueBuffer(aq, buf, 0, NULL);
}

static void
aq_in_cb(void *ctx, AudioQueueRef aq, AudioQueueBufferRef buf,
         const AudioTimeStamp *ts, UInt32 n_pkts, const AudioStreamPacketDescription *desc)
{
    (void)ctx; (void)ts; (void)n_pkts; (void)desc;
    if (buf->mAudioDataByteSize > 0) {
        in_ring_push((const int16_t *)buf->mAudioData,
                     buf->mAudioDataByteSize / sizeof(int16_t));
    }
    AudioQueueEnqueueBuffer(aq, buf, 0, NULL);
}

static bool
start_audio_output(struct call_ctx *c)
{
    struct stat sb;
    c->speaker_mode = (stat(SPEAKER_FLAG_PATH, &sb) == 0);
    if (stat(AQ_FLAG_PATH, &sb) != 0) {
        c->audio_fd = open(HAKIOS_AUDIO_DEVICE, O_WRONLY);
        if (c->audio_fd >= 0) {
            c->use_direct = true;
            dlog("output: direct %s (%s mode)", HAKIOS_AUDIO_DEVICE,
                 c->speaker_mode ? "speakerphone" : "earpiece-left");
            return true;
        }
        dlog("output: open(%s) failed: %s, trying AudioQueue", HAKIOS_AUDIO_DEVICE, strerror(errno));
    }

    @autoreleasepool {
        NSError *err = nil;
        AVAudioSession *sess = [AVAudioSession sharedInstance];
        [sess setCategory:AVAudioSessionCategoryPlayAndRecord
                     mode:AVAudioSessionModeVoiceChat
                  options:(AVAudioSessionCategoryOptionDefaultToSpeaker |
                           AVAudioSessionCategoryOptionAllowBluetooth)
                    error:&err];
        if (err) dlog("AVAudioSession setCategory warn: %s", err.localizedDescription.UTF8String);
        err = nil;
        [sess setActive:YES error:&err];
        if (err) dlog("AVAudioSession setActive warn: %s", err.localizedDescription.UTF8String);
    }

    AudioStreamBasicDescription fmt = {0};
    fmt.mSampleRate = OUT_RATE;
    fmt.mFormatID = kAudioFormatLinearPCM;
    fmt.mFormatFlags = kAudioFormatFlagIsSignedInteger | kAudioFormatFlagIsPacked;
    fmt.mBytesPerPacket = OUT_CH * sizeof(int16_t);
    fmt.mFramesPerPacket = 1;
    fmt.mBytesPerFrame = OUT_CH * sizeof(int16_t);
    fmt.mChannelsPerFrame = OUT_CH;
    fmt.mBitsPerChannel = 16;

    OSStatus st = AudioQueueNewOutput(&fmt, aq_out_cb, c, NULL, NULL, 0, &c->aq_out);
    if (st == noErr && c->aq_out) {
        UInt32 bsz = OUT_FRAMES_20MS * OUT_CH * sizeof(int16_t);
        for (int i = 0; i < AQ_NUM_BUFS; i++) {
            st = AudioQueueAllocateBuffer(c->aq_out, bsz, &c->aq_out_bufs[i]);
            if (st != noErr) break;
            memset(c->aq_out_bufs[i]->mAudioData, 0, bsz);
            c->aq_out_bufs[i]->mAudioDataByteSize = bsz;
            AudioQueueEnqueueBuffer(c->aq_out, c->aq_out_bufs[i], 0, NULL);
        }
        if (st == noErr) {
            st = AudioQueueStart(c->aq_out, NULL);
            if (st == noErr) {
                dlog("output: AudioQueue started (48kHz stereo, PlayAndRecord+DefaultToSpeaker+BT)");
                c->use_direct = false;
                return true;
            }
        }
        dlog("output: AudioQueue failed st=%d, falling back to direct %s", (int)st, HAKIOS_AUDIO_DEVICE);
        AudioQueueDispose(c->aq_out, true);
        c->aq_out = NULL;
    } else {
        dlog("output: AudioQueueNewOutput failed st=%d, falling back to direct %s", (int)st, HAKIOS_AUDIO_DEVICE);
    }

    c->audio_fd = open(HAKIOS_AUDIO_DEVICE, O_WRONLY);
    if (c->audio_fd >= 0) {
        c->use_direct = true;
        dlog("output: fallback direct %s opened", HAKIOS_AUDIO_DEVICE);
        return true;
    }
    dlog("output: fallback open(%s) failed: %s", HAKIOS_AUDIO_DEVICE, strerror(errno));
    return false;
}

static void
start_audio_input(struct call_ctx *c)
{
    uint32_t rate = c->cfg.clock_rate ? c->cfg.clock_rate : 16000;
    AudioStreamBasicDescription fmt = {0};
    fmt.mSampleRate = rate;
    fmt.mFormatID = kAudioFormatLinearPCM;
    fmt.mFormatFlags = kAudioFormatFlagIsSignedInteger | kAudioFormatFlagIsPacked;
    fmt.mBytesPerPacket = sizeof(int16_t);
    fmt.mFramesPerPacket = 1;
    fmt.mBytesPerFrame = sizeof(int16_t);
    fmt.mChannelsPerFrame = 1;
    fmt.mBitsPerChannel = 16;

    OSStatus st = AudioQueueNewInput(&fmt, aq_in_cb, c, NULL, NULL, 0, &c->aq_in);
    if (st != noErr || !c->aq_in) {
        dlog("input: AudioQueueNewInput unavailable st=%d (will send silence TX)", (int)st);
        c->aq_in = NULL;
        return;
    }
    UInt32 bsz = (rate / 50u) * sizeof(int16_t);
    for (int i = 0; i < AQ_IN_NUM_BUFS; i++) {
        st = AudioQueueAllocateBuffer(c->aq_in, bsz, &c->aq_in_bufs[i]);
        if (st != noErr) break;
        AudioQueueEnqueueBuffer(c->aq_in, c->aq_in_bufs[i], 0, NULL);
    }
    if (st == noErr) {
        st = AudioQueueStart(c->aq_in, NULL);
    }
    if (st == noErr) {
        dlog("input: AudioQueue input started (%u Hz mono)", (unsigned)rate);
    } else {
        dlog("input: AudioQueueStart failed st=%d (will send silence TX)", (int)st);
        AudioQueueDispose(c->aq_in, true);
        c->aq_in = NULL;
    }
}

static void
stop_audio(struct call_ctx *c)
{
    if (c->aq_in) {
        AudioQueueStop(c->aq_in, true);
        AudioQueueDispose(c->aq_in, true);
        c->aq_in = NULL;
    }
    if (c->aq_out) {
        AudioQueueStop(c->aq_out, true);
        AudioQueueDispose(c->aq_out, true);
        c->aq_out = NULL;
    }
    if (c->audio_fd >= 0) {
        close(c->audio_fd);
        c->audio_fd = -1;
    }
    out_ring_reset();
    in_ring_reset();
}

/* ---- Upsample mono (8k/16k) -> 48k stereo ---- */
static void
upsample_to_48k_stereo(const int16_t *mono, uint32_t in_n, uint32_t in_rate,
                       int16_t *stereo_out, int16_t *prev_sample)
{
    uint32_t ratio = (in_rate == 8000) ? 6u : (in_rate == 16000 ? 3u : 1u);
    int16_t prev = *prev_sample;
    uint32_t out_i = 0;
    for (uint32_t i = 0; i < in_n; i++) {
        int32_t cur = mono[i];
        for (uint32_t k = 1; k <= ratio; k++) {
            int16_t s = (int16_t)(prev + ((cur - prev) * (int32_t)k) / (int32_t)ratio);
            stereo_out[out_i++] = s;
            stereo_out[out_i++] = s;
        }
        prev = (int16_t)cur;
    }
    *prev_sample = prev;
}

static double
calc_rms(const int16_t *pcm, uint32_t n)
{
    if (n == 0) return 0.0;
    double sum = 0.0;
    for (uint32_t i = 0; i < n; i++) {
        double v = (double)pcm[i];
        sum += v * v;
    }
    return sqrt(sum / (double)n);
}

/* ---- EVS RTP payload parser (3GPP TS 26.445 Annex A) ---- */
static int
evs_primary_bits_from_bytes(uint32_t len)
{
    switch (len) {
        case 6:   return 48;    /* SID 2.40 kbps */
        case 7:   return 56;    /* 2.80 kbps */
        case 18:  return 144;   /* 7.20 kbps */
        case 20:  return 160;   /* 8.00 kbps */
        case 24:  return 192;   /* 9.60 kbps */
        case 33:  return 264;   /* 13.20 kbps */
        case 41:  return 328;   /* 16.40 kbps */
        case 61:  return 488;   /* 24.40 kbps */
        case 80:  return 640;   /* 32.00 kbps */
        case 120: return 960;   /* 48.00 kbps */
        case 160: return 1280;  /* 64.00 kbps */
        case 240: return 1920;  /* 96.00 kbps */
        case 320: return 2560;  /* 128.00 kbps */
        default:  return -1;
    }
}

static const int k_primary_rate_bits[16] = {
    56, 144, 160, 192, 264, 328, 488, 640, 960, 1280, 1920, 2560, 48, 0, 0, 0
};
static const int k_amrwb_io_bits[16] = {
    132, 177, 253, 285, 317, 365, 397, 461, 477, 35, 0, 0, 0, 0, 0, 0
};

static bool
evs_parse_rtp_payload(const uint8_t *pay, uint32_t pay_len,
                      const uint8_t **out_data, int *out_bits,
                      Word16 *out_amrwb_io, Word16 *out_ft, Word16 *out_qbit,
                      const char **out_kind)
{
    if (pay_len == 0) return false;

    /* 1. Try Compact EVS Primary format by exact byte length (TS 26.445 Table A.1) */
    int pbits = evs_primary_bits_from_bytes(pay_len);
    if (pbits > 0) {
        *out_data = pay;
        *out_bits = pbits;
        *out_amrwb_io = 0;
        *out_ft = 0;
        *out_qbit = 1;
        *out_kind = "compact-pri";
        return true;
    }

    /* 2. Header-Full format (TS 26.445 A.2.2): optional CMR byte (MSB=1) then ToC byte (MSB=0) */
    uint32_t off = 0;
    if ((pay[off] & 0x80) != 0) {
        off++;
        if (off >= pay_len) return false;
    }
    if ((pay[off] & 0x80) == 0) {
        uint8_t toc = pay[off++];
        Word16 evs_mode = (toc >> 5) & 1; /* 0=Primary, 1=AMR-WB IO */
        Word16 qbit = evs_mode ? ((toc >> 4) & 1) : 1;
        Word16 ft = toc & 0x0f;
        int bits = evs_mode ? k_amrwb_io_bits[ft] : k_primary_rate_bits[ft];
        uint32_t need = (uint32_t)((bits + 7) / 8);
        if (bits > 0 && off + need <= pay_len) {
            *out_data = pay + off;
            *out_bits = bits;
            *out_amrwb_io = evs_mode;
            *out_ft = ft;
            *out_qbit = qbit;
            *out_kind = evs_mode ? "hdr-io" : "hdr-pri";
            return true;
        }
        if (ft == 15) { /* NO_DATA */
            *out_data = NULL;
            *out_bits = 0;
            *out_amrwb_io = evs_mode;
            *out_ft = ft;
            *out_qbit = 1;
            *out_kind = "nodata";
            return true;
        }
    }

    return false;
}

/* ---- RX thread (RTP demux + JBM feed for EVS, direct decode for G.711) ---- */
static void *
rx_thread_fn(void *arg)
{
    struct call_ctx *c = (struct call_ctx *)arg;
    uint32_t rate = c->cfg.clock_rate ? c->cfg.clock_rate : 16000;
    uint32_t frame_samples = rate / 50u;
    int16_t prev_sample = 0;

    uint8_t pkt[1500];
    int16_t pcm[L_FRAME48k];
    int16_t stereo48[OUT_FRAMES_20MS * OUT_CH];
    bool first_evs_logged = false;
    time_t last_stat = time(NULL);

    while (c->running && !g_quit) {
        ssize_t n = read(c->data_fd, pkt, sizeof(pkt));
        if (n <= 0) {
            if (n < 0 && errno == EINTR) continue;
            dlog("rx: read returned %zd (errno=%d), exiting RX loop", n, errno);
            break;
        }
        if (n < 12) continue;

        uint8_t v = (pkt[0] >> 6) & 3;
        if (v != 2) continue;
        uint8_t p_bit = (pkt[0] >> 5) & 1;
        uint8_t x_bit = (pkt[0] >> 4) & 1;
        uint8_t cc = pkt[0] & 0x0f;
        uint8_t pt = pkt[1] & 0x7f;
        uint16_t seq = (uint16_t)(((uint16_t)pkt[2] << 8) | pkt[3]);
        uint32_t rtp_ts = ((uint32_t)pkt[4] << 24) | ((uint32_t)pkt[5] << 16) |
                          ((uint32_t)pkt[6] << 8) | (uint32_t)pkt[7];

        uint32_t hdr_len = 12u + (uint32_t)cc * 4u;
        if (hdr_len > (uint32_t)n) continue;
        if (x_bit) {
            if (hdr_len + 4u > (uint32_t)n) continue;
            uint16_t ext_words = (uint16_t)(((uint16_t)pkt[hdr_len + 2] << 8) | pkt[hdr_len + 3]);
            hdr_len += 4u + (uint32_t)ext_words * 4u;
            if (hdr_len > (uint32_t)n) continue;
        }
        uint32_t end = (uint32_t)n;
        if (p_bit && end > hdr_len) {
            uint8_t pad = pkt[end - 1];
            if (pad <= end - hdr_len) end -= pad;
        }
        if (end <= hdr_len) continue;
        const uint8_t *pay = pkt + hdr_len;
        uint32_t pay_len = end - hdr_len;

        c->rx_pkts++;
        if (c->rx_pkts <= 5) {
            dlog("rx #%u: pt=%u seq=%u ts=%u pay_len=%u hdr=%02x %02x %02x %02x",
                 c->rx_pkts, pt, seq, rtp_ts, pay_len,
                 pay_len > 0 ? pay[0] : 0, pay_len > 1 ? pay[1] : 0,
                 pay_len > 2 ? pay[2] : 0, pay_len > 3 ? pay[3] : 0);
        }

        if (c->cfg.dtmf_pt && pt == c->cfg.dtmf_pt) {
            c->rx_dtmf++;
            continue;
        }
        if (c->cfg.rx_pt && pt != c->cfg.rx_pt) {
            c->rx_other_pt++;
            continue;
        }

        if (c->cfg.codec == CODEC_EVS && c->evs_rx) {
            const uint8_t *data = NULL;
            int nbits = 0;
            Word16 is_io = 0, ft = 0, qbit = 1;
            const char *kind = "?";
            if (!evs_parse_rtp_payload(pay, pay_len, &data, &nbits, &is_io, &ft, &qbit, &kind)) {
                c->rx_decode_fail++;
                if (c->rx_decode_fail <= 5) {
                    dlog("rx: EVS unrecognized payload len=%u first=%02x %02x",
                         pay_len, pay[0], pay_len > 1 ? pay[1] : 0);
                }
                continue;
            }
            if (nbits == 0) continue; /* NO_DATA */
            uint32_t ts_ms = rtp_ts / (rate / 1000u);
            uint32_t rcv_ms = monotonic_ms() - c->call_start_ms;
            pthread_mutex_lock(&c->evs_mu);
            EVS_RX_ERROR er = EVS_RX_FeedFrame(c->evs_rx, (unsigned char *)data, (unsigned int)nbits,
                                               seq, (unsigned long)ts_ms, rcv_ms, is_io, ft, qbit);
            c->evs_rx_has_pkt = true;
            pthread_mutex_unlock(&c->evs_mu);
            if (!first_evs_logged) {
                first_evs_logged = true;
                dlog("rx: EVS JBM fed first frame (%s nbits=%d io=%d ft=%d err=%d)", kind, nbits, is_io, ft, (int)er);
            }
            if (er != EVS_RX_NO_ERROR) c->rx_decode_fail++;
            continue;
        }

        uint32_t decoded_samples = 0;
        if (c->cfg.codec == CODEC_PCMU) {
            uint32_t cnt = (pay_len > frame_samples) ? frame_samples : pay_len;
            for (uint32_t i = 0; i < cnt; i++) pcm[i] = ulaw_decode(pay[i]);
            decoded_samples = cnt;
        } else if (c->cfg.codec == CODEC_PCMA) {
            uint32_t cnt = (pay_len > frame_samples) ? frame_samples : pay_len;
            for (uint32_t i = 0; i < cnt; i++) pcm[i] = alaw_decode(pay[i]);
            decoded_samples = cnt;
        } else {
            c->rx_decode_fail++;
            continue;
        }

        if (decoded_samples > 0) {
            c->rx_decoded++;
            c->rx_rms_acc += calc_rms(pcm, decoded_samples);
            c->rx_rms_cnt++;
            for (uint32_t i = 0; i < decoded_samples; i++) {
                int v = pcm[i] < 0 ? -pcm[i] : pcm[i];
                if (v > c->rx_peak) c->rx_peak = v;
            }
            upsample_to_48k_stereo(pcm, decoded_samples, rate, stereo48, &prev_sample);
            uint32_t out_frames = decoded_samples * (OUT_RATE / rate);
            if (c->use_direct && c->audio_fd >= 0) {
                (void)write(c->audio_fd, stereo48, out_frames * OUT_CH * sizeof(int16_t));
            } else {
                out_ring_push_stereo(stereo48, out_frames);
            }
        }

        time_t now = time(NULL);
        if (now - last_stat >= 5) {
            double avg_rms = c->rx_rms_cnt ? (c->rx_rms_acc / c->rx_rms_cnt) : 0.0;
            dlog("stats: rx=%u dec=%u fail=%u other_pt=%u dtmf=%u rms=%.1f peak=%d tx=%u tx_err=%u out=%s",
                 c->rx_pkts, c->rx_decoded, c->rx_decode_fail, c->rx_other_pt, c->rx_dtmf,
                 avg_rms, c->rx_peak, c->tx_pkts, c->tx_err,
                 c->use_direct ? "direct" : "AudioQueue");
            c->rx_rms_acc = 0.0;
            c->rx_rms_cnt = 0;
            c->rx_peak = 0;
            last_stat = now;
        }
    }
    return NULL;
}

/* ---- Direct /dev/hakios-mic reader thread (48 kHz mono -> 16 kHz mono) ---- */
static void *
mic_thread_fn(void *arg)
{
    struct call_ctx *c = (struct call_ctx *)arg;
    uint32_t target_rate = c->cfg.clock_rate ? c->cfg.clock_rate : 16000;
    uint32_t decim = (target_rate == 8000) ? 6u : (target_rate == 16000 ? 3u : 1u);
    int16_t raw[OUT_FRAMES_20MS];
    int16_t out[OUT_FRAMES_20MS];
    int32_t gain = 32768;
    uint32_t out_n = OUT_FRAMES_20MS / decim;
    uint32_t left = 0;          /* samples of an unfinished group, kept at the start of raw for the next read */

    while (c->running && !g_quit && c->mic_fd >= 0) {
        ssize_t n = read(c->mic_fd, raw + left, sizeof(raw) - left * sizeof(int16_t));
        if (n <= 0) {
            if (n < 0 && errno == EINTR) continue;
            usleep(10000);
            continue;
        }
        uint32_t got = left + (uint32_t)n / sizeof(int16_t);
        uint32_t frames = got / decim;
        if (frames > out_n) frames = out_n;
        if (frames == 0) {
            left = got;
            usleep(5000);
            continue;
        }
        for (uint32_t i = 0; i < frames; i++) {
            int32_t sum = 0;
            for (uint32_t k = 0; k < decim; k++) sum += raw[i * decim + k];
            int16_t s = (int16_t)(sum / (int32_t)decim);
            /* On the speaker the microphone hears the other side too, and nothing here cancels the echo:
             * while they speak it is turned down to an eighth. */
            int32_t want = c->speaker_mode && (int32_t)(c->duck_until_ms - monotonic_ms()) > 0 ? 4096 : 32768;
            gain += (want - gain) / 64;
            s = (int16_t)(((int32_t)s * gain) >> 15);
            out[i] = s;
            int a = s < 0 ? -s : s;
            if (a > c->mic_peak) c->mic_peak = a;
        }
        c->mic_rms_acc += calc_rms(out, frames);
        c->mic_rms_cnt++;
        in_ring_push(out, frames);
        left = got - frames * decim;
        memmove(raw, raw + frames * decim, left * sizeof(int16_t));
    }
    return NULL;
}

static void
apply_route_mode(int16_t *stereo48, uint32_t out_frames, bool speaker_mode)
{
    if (speaker_mode) return;
    /* Earpiece mode: top Awinic amp (aw_dev_0 = LEFT) at 0.4x gain, bottom amp (RIGHT) muted */
    for (uint32_t i = 0; i < out_frames; i++) {
        int16_t s = stereo48[2 * i];
        stereo48[2 * i] = (int16_t)((s * 2) / 5);
        stereo48[2 * i + 1] = 0;
    }
}

/* ---- EVS JBM clock-paced playout thread (strict 20 ms ticks) ---- */
static void *
play_thread_fn(void *arg)
{
    struct call_ctx *c = (struct call_ctx *)arg;
    uint32_t rate = c->cfg.clock_rate ? c->cfg.clock_rate : 16000;
    uint32_t frame_samples = rate / 50u;
    int16_t prev_sample = 0;
    /*
     * Three frames, though one comes out: the jitter buffer stretches and shrinks speech inside this buffer
     * and asserts when it has no room (EvsRXlib.c; the reference decoder gives it 3 * L_FRAME48k too).
     */
    int16_t pcm[3 * L_FRAME48k];
    int16_t stereo48[OUT_FRAMES_20MS * OUT_CH];
    bool prefilled = false;
    time_t last_stat = time(NULL);
    uint32_t last_route_chk = monotonic_ms();

    /* Wait for first incoming EVS RTP packet, then allow 60 ms JBM prefill */
    while (c->running && !g_quit && !c->evs_rx_has_pkt) {
        usleep(5000);
    }
    if (!c->running || g_quit) return NULL;
    usleep(60000);

    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);

    while (c->running && !g_quit) {
        unsigned int n_out = 0;
        EVS_RX_ERROR er = EVS_RX_NO_ERROR;
        uint32_t sys_ms = monotonic_ms() - c->call_start_ms;
        pthread_mutex_lock(&c->evs_mu);
        if (c->evs_rx) {
            er = EVS_RX_GetSamples(c->evs_rx, &n_out, pcm, (unsigned int)(sizeof(pcm) / sizeof(pcm[0])), sys_ms);
        }
        pthread_mutex_unlock(&c->evs_mu);

        if (n_out > frame_samples) n_out = frame_samples; /* (stereo48 holds one frame) */
        if (er == EVS_RX_NO_ERROR && n_out > 0) {
            c->play_frames++;
            c->rx_decoded++;
            double level = calc_rms(pcm, n_out);
            c->rx_rms_acc += level;
            if (level > 200.0) c->duck_until_ms = monotonic_ms() + 250u;
            c->rx_rms_cnt++;
            for (uint32_t i = 0; i < n_out; i++) {
                int v = pcm[i] < 0 ? -pcm[i] : pcm[i];
                if (v > c->rx_peak) c->rx_peak = v;
            }
            upsample_to_48k_stereo(pcm, n_out, rate, stereo48, &prev_sample);
            uint32_t out_frames = n_out * (OUT_RATE / rate);
            if (c->use_direct && c->audio_fd >= 0) {
                apply_route_mode(stereo48, out_frames, c->speaker_mode);
                if (!prefilled) {
                    /* 60 ms prefill so /dev/hakios-audio ring stays ahead of wakeup jitter */
                    static const int16_t zeros[OUT_FRAMES_20MS * OUT_CH];
                    for (int k = 0; k < 3; k++) {
                        (void)write(c->audio_fd, zeros, sizeof(zeros));
                    }
                    prefilled = true;
                }
                size_t bytes = out_frames * OUT_CH * sizeof(int16_t);
                ssize_t w = write(c->audio_fd, stereo48, bytes);
                c->direct_writes++;
                if (c->direct_writes <= 3 || w < 0) {
                    dlog("play: direct audio write #%u -> %zd/%zu (errno=%d)",
                         c->direct_writes, w, bytes, w < 0 ? errno : 0);
                }
            } else {
                out_ring_push_stereo(stereo48, out_frames);
            }
        } else if (er != EVS_RX_NO_ERROR && c->play_frames < 5) {
            dlog("play: EVS_RX_GetSamples err=%d n_out=%u", (int)er, n_out);
        }

        time_t now = time(NULL);
        if (monotonic_ms() - last_route_chk >= 100u) {
            /* the call screen's Speaker button, by way of the kernel; or the flag file, for tests */
            struct hakios_call_route r = { 0, 0 };
            size_t size = sizeof(r);
            struct stat sb;
            bool spk = (sysctlbyname(HAKIOS_CALL_ROUTE_SYSCTL, &r, &size, NULL, 0) == 0 && r.generation != 0 && r.route == 1) ||
                       stat(SPEAKER_FLAG_PATH, &sb) == 0;
            if (spk != c->speaker_mode) {
                c->speaker_mode = spk;
                dlog("output: switched to %s mode", spk ? "speakerphone" : "earpiece-left");
            }
            last_route_chk = monotonic_ms();
        }
        if (now - last_stat >= 5) {
            double avg_rms = c->rx_rms_cnt ? (c->rx_rms_acc / c->rx_rms_cnt) : 0.0;
            double m_rms = c->mic_rms_cnt ? (c->mic_rms_acc / c->mic_rms_cnt) : 0.0;
            dlog("stats: rx=%u play=%u fail=%u rms=%.1f peak=%d tx=%u tx_err=%u mic_f=%u mic_rms=%.1f mic_peak=%d mode=%s",
                 c->rx_pkts, c->play_frames, c->rx_decode_fail,
                 avg_rms, c->rx_peak, c->tx_pkts, c->tx_err,
                 c->tx_mic_frames, m_rms, c->mic_peak,
                 c->use_direct ? (c->speaker_mode ? "speaker" : "earpiece") : "AudioQueue");
            c->rx_rms_acc = 0.0;
            c->rx_rms_cnt = 0;
            c->rx_peak = 0;
            c->mic_rms_acc = 0.0;
            c->mic_rms_cnt = 0;
            c->mic_peak = 0;
            last_stat = now;
        }

        /* Strict 20 ms clock pacing */
        next.tv_nsec += 20000000L;
        if (next.tv_nsec >= 1000000000L) {
            next.tv_nsec -= 1000000000L;
            next.tv_sec += 1;
        }
        struct timespec tnow;
        clock_gettime(CLOCK_MONOTONIC, &tnow);
        long ds = (long)(next.tv_sec - tnow.tv_sec);
        long dn = next.tv_nsec - tnow.tv_nsec;
        long us = ds * 1000000L + dn / 1000L;
        if (us > 0 && us < 100000L) {
            usleep((useconds_t)us);
        } else if (us < -100000L) {
            next = tnow;
        }
    }
    return NULL;
}

/* ---- TX thread ---- */
static void *
tx_thread_fn(void *arg)
{
    struct call_ctx *c = (struct call_ctx *)arg;
    uint32_t rate = c->cfg.clock_rate ? c->cfg.clock_rate : 16000;
    uint32_t frame_samples = rate / 50u;
    uint8_t pt = c->cfg.tx_pt ? c->cfg.tx_pt : 127;

    Encoder_State *evs_enc_st = NULL;
    Indice ind_list[MAX_NUM_INDICES];
    bool evs_enc_ok = false;

    if (c->cfg.codec == CODEC_EVS) {
        evs_enc_st = (Encoder_State *)calloc(1, sizeof(Encoder_State));
        if (evs_enc_st) {
            evs_enc_st->input_Fs = (Word32)rate;
            evs_enc_st->total_brate = ACELP_13k20;
            evs_enc_st->last_total_brate = ACELP_13k20;
            evs_enc_st->max_bwidth = (rate >= 16000) ? WB : NB;
            /* What io_ini_enc() sets besides. Without the mode (13.2 kbit/s is of the first) no speech is coded at all:
             * frames of the right size with nothing but noise in them. */
            evs_enc_st->codec_mode = MODE1;
            evs_enc_st->last_codec_mode = MODE1;
            evs_enc_st->rf_fec_indicator = 1;
            evs_enc_st->interval_SID = FIXED_SID_RATE;
            evs_enc_st->var_SID_rate_flag = 1;
            evs_enc_st->Opt_DTX_ON = 0;
            evs_enc_st->Opt_AMR_WB = 0;
            evs_enc_st->Opt_SC_VBR = 0;
            evs_enc_st->Opt_RF_ON = 0;
            evs_enc_st->bitstreamformat = MIME;
            evs_enc_st->ind_list = ind_list;
            init_encoder(evs_enc_st);
            reset_indices_enc(evs_enc_st);
            evs_enc_ok = true;
            dlog("tx: EVS encoder ready (input_Fs=%u, brate=13200, pt=%u)", (unsigned)rate, pt);
        }
    }

    uint16_t seq = (uint16_t)(arc4random() & 0xffffu);
    uint32_t ts = arc4random();
    uint32_t ssrc = arc4random();

    int16_t pcm[320];
    UWord8 frame_bytes[(MAX_BITS_PER_FRAME + 7) >> 3];
    uint8_t out_buf[1 + 12 + 400];

    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);

    while (c->running && !g_quit) {
        bool had_mic = in_ring_pop(pcm, frame_samples);
        if (had_mic) c->tx_mic_frames++;

        uint32_t pay_len = 0;
        if (c->cfg.codec == CODEC_EVS && evs_enc_ok) {
            Word16 frame_bits = 0;
            memset(frame_bytes, 0, sizeof(frame_bytes));
            evs_enc(evs_enc_st, pcm, (short)frame_samples);
            indices_to_serial(evs_enc_st, frame_bytes, &frame_bits);
            reset_indices_enc(evs_enc_st);
            /* indices_to_serial returns bit count (ACELP_13k20 = 264 bits = 33 bytes). */
            if (frame_bits > 0) {
                pay_len = (uint32_t)((frame_bits + 7) / 8);
                if (pay_len > 380) pay_len = 380;
                memcpy(out_buf + 1 + 12, frame_bytes, pay_len);
            }
        } else if (c->cfg.codec == CODEC_PCMU) {
            for (uint32_t i = 0; i < frame_samples; i++) out_buf[1 + 12 + i] = ulaw_encode(pcm[i]);
            pay_len = frame_samples;
        } else if (c->cfg.codec == CODEC_PCMA) {
            for (uint32_t i = 0; i < frame_samples; i++) out_buf[1 + 12 + i] = alaw_encode(pcm[i]);
            pay_len = frame_samples;
        }

        if (pay_len > 0) {
            out_buf[0] = 0x00; /* RTP (not RTCP) */
            out_buf[1] = 0x80; /* V=2 */
            out_buf[2] = (uint8_t)(pt & 0x7f);
            out_buf[3] = (uint8_t)(seq >> 8);
            out_buf[4] = (uint8_t)(seq & 0xff);
            out_buf[5] = (uint8_t)(ts >> 24);
            out_buf[6] = (uint8_t)(ts >> 16);
            out_buf[7] = (uint8_t)(ts >> 8);
            out_buf[8] = (uint8_t)(ts & 0xff);
            out_buf[9]  = (uint8_t)(ssrc >> 24);
            out_buf[10] = (uint8_t)(ssrc >> 16);
            out_buf[11] = (uint8_t)(ssrc >> 8);
            out_buf[12] = (uint8_t)(ssrc & 0xff);

            ssize_t w = write(c->data_fd, out_buf, 1 + 12 + pay_len);
            if (w < 0) {
                c->tx_err++;
                if (c->tx_err <= 5) dlog("tx: write failed errno=%d (%s)", errno, strerror(errno));
            } else {
                c->tx_pkts++;
                if (c->tx_pkts <= 3) {
                    dlog("tx #%u: pt=%u pay_len=%u mic=%d", c->tx_pkts, pt, pay_len, had_mic ? 1 : 0);
                }
            }
            seq++;
            ts += frame_samples;
        }

        /* Pace at 20 ms */
        next.tv_nsec += 20000000L;
        if (next.tv_nsec >= 1000000000L) {
            next.tv_nsec -= 1000000000L;
            next.tv_sec += 1;
        }
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        long ds = (long)(next.tv_sec - now.tv_sec);
        long dn = next.tv_nsec - now.tv_nsec;
        long us = ds * 1000000L + dn / 1000L;
        if (us > 0 && us < 100000L) {
            usleep((useconds_t)us);
        } else if (us < -100000L) {
            next = now;
        }
    }

    if (evs_enc_st) {
        destroy_encoder(evs_enc_st);
        free(evs_enc_st);
    }
    return NULL;
}

static void
stop_call(struct call_ctx *c)
{
    if (!c->running && !c->rx_started && !c->play_started && !c->mic_started && !c->tx_started) return;
    c->running = false;

    struct hakios_imsrtp_route off = {0};
    if (c->data_fd >= 0) {
        (void)ioctl(c->data_fd, HAKIOS_IMSRTP_SET_ROUTE, &off);
    }

    if (c->rx_started) {
        pthread_join(c->rx_tid, NULL);
        c->rx_started = false;
    }
    if (c->play_started) {
        pthread_join(c->play_tid, NULL);
        c->play_started = false;
    }
    if (c->mic_started) {
        pthread_join(c->mic_tid, NULL);
        c->mic_started = false;
    }
    if (c->mic_fd >= 0) {
        close(c->mic_fd);
        c->mic_fd = -1;
    }
    if (c->tx_started) {
        pthread_join(c->tx_tid, NULL);
        c->tx_started = false;
    }
    if (c->evs_rx) {
        EVS_RX_Close(&c->evs_rx);
        c->evs_rx = NULL;
    }
    if (c->evs_dec_st) {
        if (c->evs_dec_st->codec_mode != 0) {
            destroy_decoder(c->evs_dec_st);
        }
        free(c->evs_dec_st);
        c->evs_dec_st = NULL;
    }
    stop_audio(c);
    dlog("call stopped: sid=%u rx=%u play=%u dec=%u fail=%u tx=%u tx_err=%u mic_f=%u",
         c->cfg.session_id, c->rx_pkts, c->play_frames, c->rx_decoded, c->rx_decode_fail,
         c->tx_pkts, c->tx_err, c->tx_mic_frames);
}

static void
start_call(struct call_ctx *c)
{
    stop_call(c);
    c->rx_pkts = c->rx_decoded = c->rx_decode_fail = 0;
    c->rx_dtmf = c->rx_other_pt = c->play_frames = c->tx_pkts = c->tx_err = 0;
    c->rx_rms_acc = 0.0;
    c->rx_rms_cnt = 0;
    c->rx_peak = 0;
    c->mic_rms_acc = 0.0;
    c->mic_rms_cnt = 0;
    c->mic_peak = 0;
    c->direct_writes = 0;
    c->tx_mic_frames = 0;
    c->evs_rx_has_pkt = false;
    c->call_start_ms = monotonic_ms();

    struct hakios_imsrtp_route r = {0};
    r.active = 1;
    r.ip_version = c->cfg.ip_version;
    r.local_port = c->cfg.local_port;
    r.remote_port = c->cfg.remote_port;
    r.remote_rtcp = c->cfg.remote_rtcp;

    int af = (r.ip_version == 6) ? AF_INET6 : AF_INET;
    if (inet_pton(af, c->cfg.local_ip, r.local_ip) != 1 ||
        inet_pton(af, c->cfg.remote_ip, r.remote_ip) != 1) {
        dlog("start_call: inet_pton failed (v%u)", r.ip_version);
        return;
    }

    if (ioctl(c->data_fd, HAKIOS_IMSRTP_SET_ROUTE, &r) != 0) {
        dlog("start_call: SET_ROUTE failed: %s", strerror(errno));
        return;
    }
    dlog("route ON sid=%u v%u lport=%u rport=%u codec=%u rate=%u pt=%u/%u oa=%u",
         c->cfg.session_id, r.ip_version, r.local_port, r.remote_port,
         c->cfg.codec, c->cfg.clock_rate, c->cfg.rx_pt, c->cfg.tx_pt, c->cfg.octet_align);

    start_audio_output(c);
    if (!c->use_direct) {
        start_audio_input(c);
    } else {
        c->mic_fd = open(MIC_DEVICE, O_RDONLY);
        if (c->mic_fd >= 0) {
            dlog("input: direct %s opened", MIC_DEVICE);
        } else {
            dlog("input: %s unavailable (%s); TX will send silence", MIC_DEVICE, strerror(errno));
        }
    }

    if (c->cfg.codec == CODEC_EVS) {
        uint32_t rate = c->cfg.clock_rate ? c->cfg.clock_rate : 16000;
        c->evs_dec_st = (Decoder_State *)calloc(1, sizeof(Decoder_State));
        if (c->evs_dec_st) {
            c->evs_dec_st->output_Fs = (Word32)rate;
            c->evs_dec_st->bitstreamformat = VOIP_RTPDUMP;
            c->evs_dec_st->cldfbAna = c->evs_dec_st->cldfbBPF = c->evs_dec_st->cldfbSyn = NULL;
            c->evs_dec_st->hFdCngDec = NULL;
            c->evs_dec_st->codec_mode = 0;
            EVS_RX_ERROR er = EVS_RX_Open(&c->evs_rx, c->evs_dec_st, 60);
            if (er == EVS_RX_NO_ERROR) {
                dlog("rx: EVS JBM opened (output_Fs=%u, safety=60ms)", (unsigned)rate);
            } else {
                dlog("rx: EVS_RX_Open failed err=%d", (int)er);
                free(c->evs_dec_st);
                c->evs_dec_st = NULL;
                c->evs_rx = NULL;
            }
        }
    }

    c->running = true;
    if (pthread_create(&c->rx_tid, NULL, rx_thread_fn, c) == 0) {
        c->rx_started = true;
    }
    if (c->evs_rx && pthread_create(&c->play_tid, NULL, play_thread_fn, c) == 0) {
        c->play_started = true;
    }
    if (c->mic_fd >= 0 && pthread_create(&c->mic_tid, NULL, mic_thread_fn, c) == 0) {
        c->mic_started = true;
    }
    if (pthread_create(&c->tx_tid, NULL, tx_thread_fn, c) == 0) {
        c->tx_started = true;
    }
}

static void
on_sig(int s)
{
    (void)s;
    g_quit = 1;
}

/* --mic-test [SECONDS]: the microphone's level, printed; the sound itself goes nowhere */
static int
mic_test(int seconds)
{
    int16_t raw[OUT_FRAMES_20MS];
    int fd = open(MIC_DEVICE, O_RDONLY);
    if (fd < 0) {
        perror(MIC_DEVICE);
        return 1;
    }
    for (int s = 0; s < seconds; s++) {
        double acc = 0;
        uint32_t cnt = 0;
        int peak = 0;
        uint32_t end = monotonic_ms() + 1000;
        while ((int32_t)(end - monotonic_ms()) > 0) {
            ssize_t n = read(fd, raw, sizeof(raw));
            if (n <= 0) {
                usleep(5000);
                continue;
            }
            uint32_t got = (uint32_t)n / sizeof(int16_t);
            for (uint32_t i = 0; i < got; i++) {
                int a = raw[i] < 0 ? -raw[i] : raw[i];
                acc += (double)raw[i] * raw[i];
                if (a > peak) peak = a;
            }
            cnt += got;
        }
        printf("second %d: %u samples, rms %.1f, peak %d\n", s + 1, cnt, cnt ? sqrt(acc / cnt) : 0.0, peak);
        fflush(stdout);
    }
    close(fd);
    return 0;
}

int
main(int argc, char **argv)
{
    if (argc > 1 && strcmp(argv[1], "--mic-test") == 0) {
        int secs = argc > 2 ? atoi(argv[2]) : 4;
        return mic_test(secs < 1 ? 1 : secs > 30 ? 30 : secs);
    }
    if (argc > 1 && strcmp(argv[1], "-d") == 0) {
        if (daemon(0, 0) != 0) {
            perror("daemon");
            return 1;
        }
        /* A parent that starts the program again if it crashes: else no call has sound until the next boot. */
        for (;;) {
            int status = 0;
            pid_t child = fork();
            if (child < 0) return 1;
            if (child == 0) break;
            while (waitpid(child, &status, 0) < 0 && errno == EINTR) {
            }
            if (!WIFSIGNALED(status) || WTERMSIG(status) == SIGTERM || WTERMSIG(status) == SIGINT) return 0;
            dlog("crashed (signal %d): started again", WTERMSIG(status));
            sleep(1);
        }
    }
    signal(SIGTERM, on_sig);
    signal(SIGINT, on_sig);
    signal(SIGPIPE, SIG_IGN);

    /* Replace any prior instance cleanly using PID file */
    FILE *pf = fopen(PID_PATH, "r");
    if (pf) {
        int old_pid = 0;
        if (fscanf(pf, "%d", &old_pid) == 1 && old_pid > 1 && old_pid != getpid()) {
            kill(old_pid, SIGTERM);
            usleep(200000);
        }
        fclose(pf);
    }
    pf = fopen(PID_PATH, "w");
    if (pf) {
        fprintf(pf, "%d\n", getpid());
        fclose(pf);
    }

    dlog("daemon starting (pid=%d)", getpid());

    int ctl_fd = open(HAKIOS_IMSRTP_DEVICE, O_RDONLY);
    int data_fd = open(HAKIOS_IMSRTP_DATA_DEVICE, O_RDWR);
    if (ctl_fd < 0 || data_fd < 0) {
        dlog("failed to open devices: ctl=%d(%s) data=%d(%s)",
             ctl_fd, ctl_fd < 0 ? strerror(errno) : "ok",
             data_fd, data_fd < 0 ? strerror(errno) : "ok");
        return 1;
    }
    dlog("opened %s and %s", HAKIOS_IMSRTP_DEVICE, HAKIOS_IMSRTP_DATA_DEVICE);

    struct call_ctx ctx;
    memset(&ctx, 0, sizeof(ctx));
    pthread_mutex_init(&ctx.evs_mu, NULL);
    ctx.data_fd = data_fd;
    ctx.audio_fd = -1;
    ctx.mic_fd = -1;

    struct hakios_imsrtp_event ev;
    while (!g_quit) {
        ssize_t n = read(ctl_fd, &ev, sizeof(ev));
        if (n < 0) {
            if (errno == EINTR) continue;
            dlog("ctl read err=%d (%s)", errno, strerror(errno));
            break;
        }
        if (n != (ssize_t)sizeof(ev)) continue;

        switch (ev.kind) {
            case HAKIOS_IMSRTP_INIT:
                dlog("event INIT sid=%u v%u lport=%u", ev.session_id, ev.ip_version, ev.local_port);
                ctx.cfg = ev;
                break;
            case HAKIOS_IMSRTP_CONFIG:
                dlog("event CONFIG sid=%u v%u lport=%u rport=%u codec=%u rate=%u pt=%u/%u dtmf=%u oa=%u",
                     ev.session_id, ev.ip_version, ev.local_port, ev.remote_port,
                     ev.codec, ev.clock_rate, ev.rx_pt, ev.tx_pt, ev.dtmf_pt, ev.octet_align);
                ctx.cfg = ev;
                break;
            case HAKIOS_IMSRTP_START:
                dlog("event START sid=%u dir=0x%x", ev.session_id, ev.direction);
                if (ev.remote_port) ctx.cfg = ev;
                start_call(&ctx);
                break;
            case HAKIOS_IMSRTP_STOP:
                dlog("event STOP sid=%u", ev.session_id);
                stop_call(&ctx);
                break;
            case HAKIOS_IMSRTP_UNINIT:
                dlog("event UNINIT sid=%u", ev.session_id);
                stop_call(&ctx);
                break;
            case HAKIOS_IMSRTP_DTMF:
                dlog("event DTMF sid=%u digit=%u dur=%u", ev.session_id, ev.dtmf_digit, ev.dtmf_duration);
                break;
            default:
                dlog("event kind=%u sid=%u", ev.kind, ev.session_id);
                break;
        }
    }

    stop_call(&ctx);
    close(data_fd);
    close(ctl_fd);
    dlog("daemon exiting");
    return 0;
}
