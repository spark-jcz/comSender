/*
 * rx_mon.c -- 串口协议 v1.1 接收端监视器（模拟飞控侧解析）
 *
 * 只读不写，可以在真实串口上挂着跑，也可以从 stdin / 文件读二进制流：
 *   ./rx_mon -p /dev/ttyUSB0            # 监听串口
 *   ./rx_mon -p - < /tmp/stream.bin     # 解析抓下来的流
 *   cat /tmp/stream.bin | ./rx_mon -p -
 *
 * 用途：在飞控端控制函数写出来之前，先确认视觉端发出的每一帧都能被
 * 正确同步、校验、解析，且字段数值符合预期。
 */
#define _GNU_SOURCE

#include "com_proto.h"

#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define DEFAULT_PORT "/dev/ttyS9"
#define DEFAULT_BAUD 460800

#define HB_TIMEOUT_MS    400   /* 协议建议：连续 400ms 无心跳判链路中断 */
#define VIDEO_TIMEOUT_MS 300   /* 协议建议：bit2 为 0 持续 300ms 判视频失效 */

static volatile sig_atomic_t g_stop = 0;
static int g_quiet = 0;
static int g_hex = 0;
static int g_fd = -1;

static int64_t mono_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000 + (int64_t)(ts.tv_nsec / 1000);
}

static void on_signal(int sig)
{
    (void)sig;
    g_stop = 1;
}

static speed_t baud_to_speed(int baud)
{
    switch (baud) {
    case 9600:   return B9600;
    case 19200:  return B19200;
    case 38400:  return B38400;
    case 57600:  return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default:     return 0;
    }
}

static int open_serial(const char *dev, int baud)
{
    struct termios tio;
    speed_t sp = baud_to_speed(baud);
    int fd;

    if (sp == 0) {
        fprintf(stderr, "[ERR] 不支持的波特率 %d\n", baud);
        return -1;
    }
    fd = open(dev, O_RDONLY | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        fprintf(stderr, "[ERR] 打开 %s 失败: %s\n", dev, strerror(errno));
        return -1;
    }
    if (tcgetattr(fd, &tio) == 0) {
        cfmakeraw(&tio);
        tio.c_cflag |= (CLOCAL | CREAD);
        tio.c_cflag &= ~CRTSCTS;
        tio.c_cc[VMIN]  = 0;
        tio.c_cc[VTIME] = 0;
        cfsetispeed(&tio, sp);
        cfsetospeed(&tio, sp);
        tcsetattr(fd, TCSANOW, &tio);
    }
    tcflush(fd, TCIFLUSH);
    return fd;
}

/* ---------------- 统计 ---------------- */

typedef struct {
    unsigned long hb, wp, img, img_valid, img_invalid;
    unsigned long bytes;
    unsigned long badck, resync;
    int64_t last_hb_rx;
    int64_t hb_interval_sum;
    unsigned long hb_interval_n;
    uint8_t last_status;
    int have_status;
    int64_t last_img_rx;
} stats_t;

static void status_str(uint8_t st, char *buf, size_t n)
{
    snprintf(buf, n, "%s%s%s%s",
             (st & COM_ST_VISION_ALIVE)    ? "ALIVE " : "-ALIVE ",
             (st & COM_ST_WAYPOINT_LOADED) ? "WP "    : "-WP ",
             (st & COM_ST_VIDEO_VALID)     ? "VIDEO " : "-VIDEO ",
             (st & COM_ST_TARGET_PRESENT)  ? "TGT"    : "-TGT");
}

static void handle_frame(const uint8_t *f, stats_t *s, int64_t now)
{
    uint8_t type = f[10];
    char stbuf[64];

    if (g_hex) {
        com_hexdump("    raw: ", f, COM_FRAME_LEN);
    }

    switch (type) {
    case COM_T_HEARTBEAT: {
        com_heartbeat hb;
        if (com_parse_heartbeat(f, &hb) != 0) {
            return;
        }
        if (s->last_hb_rx) {
            int64_t d = now - s->last_hb_rx;
            s->hb_interval_sum += d;
            s->hb_interval_n++;
        }
        s->last_hb_rx = now;
        s->hb++;
        s->last_status = hb.status;
        s->have_status  = 1;

        if (!g_quiet) {
            status_str(hb.status, stbuf, sizeof(stbuf));
            printf("[HB ] ts=%-8u seq=%-5u status=0x%02X [%s] mode=0x%02X\n",
                   (unsigned)hb.ts_ms, (unsigned)hb.seq,
                   hb.status, stbuf, hb.mode);
        }
        break;
    }
    case COM_T_WAYPOINT: {
        com_waypoints w;
        int i;
        if (com_parse_waypoints(f, &w) != 0) {
            return;
        }
        s->wp++;
        if (!g_quiet) {
            printf("[WP ] ts=%-8u speed=%u cm/s\n", (unsigned)w.ts_ms,
                   (unsigned)w.speed_cms);
            for (i = 0; i < COM_WP_COUNT; i++) {
                printf("       wp%d = (%.6f, %.6f, %.6f)\n", i,
                       w.wp[i].x, w.wp[i].y, w.wp[i].z);
            }
        }
        break;
    }
    case COM_T_IMAGE: {
        com_image im;
        int cx, cy, w_box, h_box;
        if (com_parse_image(f, &im) != 0) {
            return;
        }
        s->img++;
        s->last_img_rx = now;
        if (im.valid) {
            s->img_valid++;
        } else {
            s->img_invalid++;
        }
        cx    = (im.box.tl.x + im.box.br.x) / 2;
        cy    = (im.box.tl.y + im.box.br.y) / 2;
        w_box = im.box.tr.x - im.box.tl.x;
        h_box = im.box.bl.y - im.box.tl.y;

        if (!g_quiet) {
            if (im.valid) {
                printf("[IMG] ts=%-8u valid=1 conf=%u TL=(%d,%d) TR=(%d,%d) "
                       "BR=(%d,%d) BL=(%d,%d)  -> center=(%d,%d) box=%dx%d\n",
                       (unsigned)im.ts_ms, (unsigned)im.confidence,
                       im.box.tl.x, im.box.tl.y, im.box.tr.x, im.box.tr.y,
                       im.box.br.x, im.box.br.y, im.box.bl.x, im.box.bl.y,
                       cx, cy, w_box, h_box);
            } else {
                printf("[IMG] ts=%-8u valid=0（无目标）\n", (unsigned)im.ts_ms);
            }
        }
        break;
    }
    default:
        break;
    }
}

int main(int argc, char **argv)
{
    const char *port = DEFAULT_PORT;
    int baud = DEFAULT_BAUD;
    int summary_ms = 1000;
    int i;

    static const struct option opts[] = {
        { "port",    required_argument, NULL, 'p' },
        { "baud",    required_argument, NULL, 'b' },
        { "quiet",   no_argument,       NULL, 'q' },
        { "hex",     no_argument,       NULL, 'x' },
        { "summary", required_argument, NULL, 's' },
        { "help",    no_argument,       NULL, 'h' },
        { NULL, 0, NULL, 0 }
    };

    while ((i = getopt_long(argc, argv, "p:b:qs:xh", opts, NULL)) != -1) {
        switch (i) {
        case 'p': port = optarg;             break;
        case 'b': baud = atoi(optarg);       break;
        case 'q': g_quiet = 1;               break;
        case 'x': g_hex = 1;                 break;
        case 's': summary_ms = atoi(optarg); break;
        case 'h':
            printf("用法: %s [-p 串口|-] [-b 波特率] [-q] [-x] [-s 统计周期ms]\n",
                   argv[0]);
            printf("  -p -        从 stdin 读（配合重定向或管道）\n");
            printf("  -q          不打印逐帧信息\n");
            printf("  -x          每帧附原始 HEX\n");
            return 0;
        default:
            return 1;
        }
    }
    if (summary_ms < 200) {
        summary_ms = 200;
    }

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    if (strcmp(port, "-") == 0) {
        g_fd = STDIN_FILENO;
        fprintf(stderr, "[INFO] 从 stdin 读取\n");
    } else {
        g_fd = open_serial(port, baud);
        if (g_fd < 0) {
            return 1;
        }
        fprintf(stderr, "[INFO] 监听 %s @ %d bps（只读）\n", port, baud);
    }

    com_rx rx;
    com_rx_init(&rx);

    stats_t st;
    memset(&st, 0, sizeof(st));

    uint8_t buf[4096];
    uint8_t frame[COM_FRAME_LEN];

    int64_t t_start   = mono_us();
    int64_t next_stat = t_start + (int64_t)summary_ms * 1000;
    int64_t last_hb_warn  = 0;
    int64_t last_vid_warn = 0;

    unsigned long prev_hb = 0, prev_img = 0;

    fprintf(stderr, "[INFO] 等待数据... (Ctrl-C 结束)\n");

    while (!g_stop) {
        struct pollfd pfd;
        int pr;

        pfd.fd      = g_fd;
        pfd.events  = POLLIN;
        pfd.revents = 0;

        pr = poll(&pfd, 1, 100);
        if (pr > 0 && (pfd.revents & (POLLHUP | POLLERR | POLLNVAL))) {
            fprintf(stderr, "[WARN] 串口挂断/错误\n");
            break;
        }
        if (pr > 0 && (pfd.revents & POLLIN)) {
            ssize_t n = read(g_fd, buf, sizeof(buf));
            if (n > 0) {
                /*
                 * 分块喂入并及时消费：一次 read 可能远超 com_rx 缓冲，
                 * 直接整块 push 会因容量不足丢数据。
                 */
                size_t off = 0;
                while (off < (size_t)n) {
                    size_t chunk = (size_t)n - off;
                    if (chunk > 256) {
                        chunk = 256;
                    }
                    com_rx_push(&rx, buf + off, chunk);
                    off += chunk;
                    st.bytes += (unsigned long)chunk;
                    while (com_rx_pop(&rx, frame)) {
                        handle_frame(frame, &st, mono_us());
                    }
                }
            } else if (n == 0) {
                if (g_fd == STDIN_FILENO) {
                    break;   /* 文件读完 */
                }
            } else if (errno != EAGAIN && errno != EINTR) {
                fprintf(stderr, "[ERR] read: %s\n", strerror(errno));
                break;
            }
        }

        while (com_rx_pop(&rx, frame)) {
            handle_frame(frame, &st, mono_us());
        }

        int64_t now = mono_us();

        /* 断流告警 */
        if (st.last_hb_rx && (now - st.last_hb_rx) > HB_TIMEOUT_MS * 1000LL) {
            if (now - last_hb_warn > 1000000) {
                printf("[WARN] 已 %lld ms 未收到心跳\n",
                       (long long)((now - st.last_hb_rx) / 1000));
                last_hb_warn = now;
            }
        }
        if (st.have_status && !(st.last_status & COM_ST_VIDEO_VALID)) {
            if (now - last_vid_warn > 2000000) {
                printf("[WARN] status.bit2(VIDEO_VALID)=0 —— 视频流失效，"
                       "心跳仍在\n");
                last_vid_warn = now;
            }
        }

        /* 周期统计 */
        if (now >= next_stat) {
            double secs = (double)summary_ms / 1000.0;
            double hb_hz = (double)(st.hb - prev_hb) / secs;
            double im_hz = (double)(st.img - prev_img) / secs;
            double avg_int = st.hb_interval_n
                             ? (double)st.hb_interval_sum / (double)st.hb_interval_n / 1000.0
                             : 0.0;
            char stbuf[64];

            st.badck  = (unsigned long)rx.bad_frames;
            st.resync = (unsigned long)rx.resync_bytes;

            if (st.have_status) {
                status_str(st.last_status, stbuf, sizeof(stbuf));
            } else {
                snprintf(stbuf, sizeof(stbuf), "(无心跳)");
            }

            printf("[STAT] HB %.1f Hz(间隔均 %.0f ms) | IMG %.1f Hz(有效 %lu / 无效 %lu)"
                   " | 累计 %lu 字节 | 坏帧 %lu | 重同步 %lu | status [%s]\n",
                   hb_hz, avg_int, im_hz, st.img_valid, st.img_invalid,
                   st.bytes, st.badck, st.resync, stbuf);

            st.hb_interval_sum = 0;
            st.hb_interval_n   = 0;
            prev_hb  = st.hb;
            prev_img = st.img;
            next_stat += (int64_t)summary_ms * 1000;
            if (next_stat < now) {
                next_stat = now + (int64_t)summary_ms * 1000;
            }
        }
    }

    printf("\n==== 汇总 ====\n");
    printf("运行 %.1f s\n", (double)(mono_us() - t_start) / 1000000.0);
    printf("心跳 %lu | 航迹 %lu 帧 | 图像 %lu 帧（有效 %lu / 无效 %lu）\n",
           st.hb, st.wp, st.img, st.img_valid, st.img_invalid);
    printf("接收 %lu 字节 | 坏帧 %lu | 重同步丢弃 %lu 字节\n",
           st.bytes, (unsigned long)rx.bad_frames,
           (unsigned long)rx.resync_bytes);

    if (g_fd != STDIN_FILENO && g_fd >= 0) {
        close(g_fd);
    }
    return 0;
}
