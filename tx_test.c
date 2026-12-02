/*
 * tx_test.c -- 串口协议 v1.1 发送端测试程序（视觉端角色）
 *
 * 独立于 rknn_yolo_project，用于在板子上先验证协议本身，确认无误后再把
 * com_proto.c/h 移植进 yolo_main.cpp。
 *
 * 功能：
 *   - 心跳帧 5Hz，独立线程
 *   - 航迹帧：轮询 JSON，内容变化时连发 3 帧
 *   - 图像帧：13.8Hz，模拟目标运动（可切换场景）
 *   - 可选：模拟视频断流（清 status.bit2/bit3 并停发图像帧）
 *   - --once：只生成各类帧各一帧并打印 HEX，不开串口、不跑线程
 *   - -p -：把二进制流写到 stdout，可重定向给 rx_mon 或文件
 *
 * 编译： make
 * 用法： ./tx_test --help
 */
#define _GNU_SOURCE

#include "com_proto.h"
#include "json_lite.h"

#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define DEFAULT_PORT  "/dev/ttyS9"
#define DEFAULT_BAUD  460800
#define DEFAULT_JSON  "/home/forlinx/receive/waypoints.json"
#define DEFAULT_RATE  13.8

/* ---------------- 全局 ---------------- */

static volatile sig_atomic_t g_stop = 0;
static int      g_fd      = -1;
static int      g_verbose = 1;
static pthread_mutex_t g_wr_lock = PTHREAD_MUTEX_INITIALIZER;

static int64_t  g_t0_us = 0;
static volatile uint8_t g_status = COM_ST_VISION_ALIVE | COM_ST_VIDEO_VALID;

/* ---------------- 小工具 ---------------- */

static int64_t mono_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000 + (int64_t)(ts.tv_nsec / 1000);
}

static uint32_t now_ms(void)
{
    int64_t d = (mono_us() - g_t0_us) / 1000;
    if (d < 0) {
        d = 0;
    }
    return (uint32_t)d;
}

static void sleep_until_us(int64_t target)
{
    struct timespec ts;
    ts.tv_sec  = (time_t)(target / 1000000);
    ts.tv_nsec = (long)((target % 1000000) * 1000);
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR) {
        if (g_stop) {
            break;
        }
    }
}

static void on_signal(int sig)
{
    (void)sig;
    g_stop = 1;
}

/* ---------------- 串口 ---------------- */

static speed_t baud_to_speed(int baud)
{
    switch (baud) {
    case 9600:    return B9600;
    case 19200:   return B19200;
    case 38400:   return B38400;
    case 57600:   return B57600;
    case 115200:  return B115200;
    case 230400:  return B230400;
    case 460800:  return B460800;
    case 921600:  return B921600;
    default:      return 0;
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
    fd = open(dev, O_RDWR | O_NOCTTY);
    if (fd < 0) {
        fprintf(stderr, "[ERR] 打开 %s 失败: %s\n", dev, strerror(errno));
        return -1;
    }
    if (tcgetattr(fd, &tio) != 0) {
        fprintf(stderr, "[ERR] tcgetattr: %s\n", strerror(errno));
        close(fd);
        return -1;
    }
    cfmakeraw(&tio);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CRTSCTS;
    tio.c_iflag &= ~(IXON | IXOFF | IXANY);
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 0;
    cfsetispeed(&tio, sp);
    cfsetospeed(&tio, sp);
    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        fprintf(stderr, "[ERR] tcsetattr: %s\n", strerror(errno));
        close(fd);
        return -1;
    }
    tcflush(fd, TCIOFLUSH);
    return fd;
}

static int write_all(int fd, const uint8_t *p, size_t n, int do_drain)
{
    size_t off = 0;

    while (off < n) {
        ssize_t w = write(fd, p + off, n - off);
        if (w < 0) {
            if (errno == EINTR) {
                continue;
            }
            fprintf(stderr, "[ERR] write: %s\n", strerror(errno));
            return -1;
        }
        off += (size_t)w;
    }
    if (do_drain) {
        tcdrain(fd);
    }
    return 0;
}

/* ---------------- 帧发送 ---------------- */

/* ---------------- 心跳线程 ---------------- */

typedef struct {
    uint8_t  frame[COM_FRAME_LEN];
    uint16_t seq;
    int      sent;
} hb_ctx;

static void *heartbeat_thread(void *arg)
{
    hb_ctx *c = (hb_ctx *)arg;
    int64_t next = mono_us();

    while (!g_stop) {
        com_pack_heartbeat(c->frame, now_ms(), g_status, c->seq++);
        if (g_fd >= 0) {
            pthread_mutex_lock(&g_wr_lock);
            write_all(g_fd, c->frame, COM_FRAME_LEN, 1);
            pthread_mutex_unlock(&g_wr_lock);
        } else if (g_verbose) {
            com_hexdump("[HB] ", c->frame, COM_FRAME_LEN);
        }
        c->sent++;
        next += (int64_t)COM_HB_PERIOD_MS * 1000;
        if (next < mono_us()) {
            next = mono_us() + (int64_t)COM_HB_PERIOD_MS * 1000;
        }
        sleep_until_us(next);
    }
    return NULL;
}

/* ---------------- 航迹 JSON ---------------- */

typedef struct {
    off_t          size;
    struct timespec mtime;
    ino_t          ino;
} file_sig;

static int sig_equal(const file_sig *a, const file_sig *b)
{
    return a->size == b->size && a->ino == b->ino &&
           a->mtime.tv_sec == b->mtime.tv_sec &&
           a->mtime.tv_nsec == b->mtime.tv_nsec;
}

static int get_sig(const char *path, file_sig *s)
{
    struct stat st;
    if (stat(path, &st) != 0) {
        return -1;
    }
    if (!S_ISREG(st.st_mode)) {
        return -1;
    }
    s->size  = st.st_size;
    s->ino   = st.st_ino;
    s->mtime = st.st_mtim;
    return 0;
}

static char *read_text(const char *path)
{
    FILE *fp = fopen(path, "rb");
    long n;
    char *buf;

    if (!fp) {
        return NULL;
    }
    if (fseek(fp, 0, SEEK_END) != 0) {
        fclose(fp);
        return NULL;
    }
    n = ftell(fp);
    if (n < 0 || n > (1L << 20)) {
        fclose(fp);
        return NULL;
    }
    rewind(fp);
    buf = (char *)malloc((size_t)n + 1);
    if (!buf) {
        fclose(fp);
        return NULL;
    }
    if (fread(buf, 1, (size_t)n, fp) != (size_t)n) {
        free(buf);
        fclose(fp);
        return NULL;
    }
    buf[n] = '\0';
    fclose(fp);
    return buf;
}

static uint64_t fnv1a64(const void *data, size_t n)
{
    const uint8_t *p = (const uint8_t *)data;
    uint64_t h = 1469598103934665603ULL;
    size_t i;

    for (i = 0; i < n; i++) {
        h ^= p[i];
        h *= 1099511628211ULL;
    }
    return h;
}

static file_sig g_last_sig;
static int      g_have_sig = 0;
static uint64_t g_last_hash = 0;
static int      g_have_hash = 0;

/* 返回本轮是否真的发了航迹帧 */
/* force=1 时跳过"文件签名"和"内容哈希"两层去重，无条件重发一轮。
   用于联调：仿真机/飞控可能在启动瞬间错过那 3 帧，之后内容不变就再也收不到。 */
static int poll_waypoints(const char *path, int force)
{
    file_sig sig;
    char *text;
    jl_waypoints jw;
    char err[128];
    com_vec3f wp[COM_WP_COUNT];
    uint8_t frame[COM_FRAME_LEN];
    uint16_t speed_cms;
    uint64_t h;
    double sp;
    int i;

    if (get_sig(path, &sig) != 0) {
        /* 文件不存在是正常状态（总控机可能还没下发航迹），
           但 200ms 轮询一次会把日志刷爆，这里节流到每 5 秒最多一条。 */
        static int64_t last_warn_us = 0;
        int64_t nowp = mono_us();
        if (last_warn_us == 0 || nowp - last_warn_us > 5000000) {
            fprintf(stderr, "[WP] 暂时读不到 %s（每 5 秒最多提示一次）\n", path);
            last_warn_us = nowp;
        }
        return 0;
    }
    if (!force && g_have_sig && sig_equal(&sig, &g_last_sig)) {
        return 0;
    }
    g_last_sig  = sig;
    g_have_sig  = 1;

    text = read_text(path);
    if (!text) {
        fprintf(stderr, "[WP] 读取失败，保留上一份有效航迹\n");
        return 0;
    }
    if (jl_parse_waypoints(text, &jw, err, sizeof(err)) != 0) {
        fprintf(stderr, "[WP] JSON 解析失败：%s（保留上一份有效航迹）\n", err);
        free(text);
        return 0;
    }
    free(text);

    if (jw.n_wp != COM_WP_COUNT) {
        fprintf(stderr, "[WP] 航迹点数 %d != %d，拒绝本次\n", jw.n_wp, COM_WP_COUNT);
        return 0;
    }

    sp = jw.has_speed ? jw.speed : 2.0;
    if (sp < 0.0) {
        sp = 0.0;
    }
    speed_cms = (uint16_t)(sp * 100.0 + 0.5);

    for (i = 0; i < COM_WP_COUNT; i++) {
        wp[i].x = (float)jw.wp[i][0];
        wp[i].y = (float)jw.wp[i][1];
        wp[i].z = (float)jw.wp[i][2];
    }

    /* 用 payload 字节算哈希：格式差异（空格/精度写法）不影响判定 */
    com_pack_waypoints(frame, 0, speed_cms, wp);
    h = fnv1a64(&frame[11], COM_PAYLOAD_LEN);
    if (!force && g_have_hash && h == g_last_hash) {
        if (g_verbose) {
            printf("[WP] 内容未变化（hash 相同），不发\n");
        }
        return 0;
    }
    g_last_hash = h;
    g_have_hash = 1;
    g_status |= COM_ST_WAYPOINT_LOADED;

    /* 连发 3 帧，整段持锁，中间不插入图像帧 */
    com_pack_waypoints(frame, now_ms(), speed_cms, wp);
    if (g_fd >= 0) {
        pthread_mutex_lock(&g_wr_lock);
        for (i = 0; i < COM_WP_BURST; i++) {
            write_all(g_fd, frame, COM_FRAME_LEN, (i == COM_WP_BURST - 1));
        }
        pthread_mutex_unlock(&g_wr_lock);
    } else {
        for (i = 0; i < COM_WP_BURST; i++) {
            com_hexdump("[WP] ", frame, COM_FRAME_LEN);
        }
    }
    printf("[WP] 已连发 %d 帧航迹 | speed=%u cm/s | wp0=(%.2f,%.2f,%.2f) wp4=(%.2f,%.2f,%.2f)\n",
           COM_WP_BURST, (unsigned)speed_cms,
           wp[0].x, wp[0].y, wp[0].z, wp[4].x, wp[4].y, wp[4].z);
    return 1;
}

/* ---------------- 图像帧模拟 ---------------- */

static void make_box(double t, const char *scen, com_box *box, uint8_t *valid,
                     uint8_t *conf, double *w_out, double *h_out)
{
    double cx, cy, w, h;

    if (strcmp(scen, "none") == 0) {
        *valid = 0;
        *conf  = 0;
        if (w_out) {
            *w_out = 0;
        }
        if (h_out) {
            *h_out = 0;
        }
        return;
    }

    *valid = 1;

    if (strcmp(scen, "static-right") == 0) {
        cx = 500.0; cy = 0.0;   w = 320.0; h = 180.0;
    } else if (strcmp(scen, "static-down") == 0) {
        cx = 0.0;   cy = 300.0; w = 320.0; h = 180.0;
    } else if (strcmp(scen, "static-center") == 0) {
        cx = 0.0;   cy = 0.0;   w = 320.0; h = 180.0;
    } else { /* motion */
        cx = 600.0 * sin(2.0 * M_PI * 0.20 * t);
        cy = 300.0 * sin(2.0 * M_PI * 0.13 * t + 0.7);
        w  = 240.0 + 160.0 * sin(2.0 * M_PI * 0.07 * t);
        h  = w * 9.0 / 16.0;
    }

    box->tl.x = (int16_t)lround(cx - w / 2.0);
    box->tl.y = (int16_t)lround(cy - h / 2.0);
    box->tr.x = (int16_t)lround(cx + w / 2.0);
    box->tr.y = (int16_t)lround(cy - h / 2.0);
    box->br.x = (int16_t)lround(cx + w / 2.0);
    box->br.y = (int16_t)lround(cy + h / 2.0);
    box->bl.x = (int16_t)lround(cx - w / 2.0);
    box->bl.y = (int16_t)lround(cy + h / 2.0);

    *conf  = (uint8_t)(70 + 15 * (0.5 + 0.5 * sin(2.0 * M_PI * 0.5 * t)));
    if (w_out) {
        *w_out = w;
    }
    if (h_out) {
        *h_out = h;
    }
}

/* ---------------- --once 模式 ---------------- */

static void run_once(const char *json_path, const char *scen, int has_json)
{
    uint8_t f[COM_FRAME_LEN];
    com_box box = {0};
    uint8_t valid, conf;

    printf("==== 帧 1/4：心跳（status=0x0F 全置位）====\n");
    com_pack_heartbeat(f, 1234, COM_ST_VISION_ALIVE | COM_ST_WAYPOINT_LOADED |
                       COM_ST_VIDEO_VALID | COM_ST_TARGET_PRESENT, 42);
    com_hexdump("", f, COM_FRAME_LEN);
    printf("     偏移 0-1:A5 DA  2-3:4A 00(=74)  4-7:ts  10:01  "
           "11:0F(status) 12:FF(mode) 13-14:2A 00(seq=42)\n\n");

    if (has_json) {
        printf("==== 帧 2/4：航迹（读 %s）====\n", json_path);
        /* 复用 poll_waypoints 的解析路径，但直接打印 */
        char *text = read_text(json_path);
        jl_waypoints jw;
        char err[128] = "航迹点数不是 5";
        if (text && jl_parse_waypoints(text, &jw, err, sizeof(err)) == 0 &&
            jw.n_wp == COM_WP_COUNT) {
            com_vec3f wp[COM_WP_COUNT];
            double sp = jw.has_speed ? jw.speed : 2.0;
            uint16_t sc = (uint16_t)(sp * 100.0 + 0.5);
            int i;
            for (i = 0; i < COM_WP_COUNT; i++) {
                wp[i].x = (float)jw.wp[i][0];
                wp[i].y = (float)jw.wp[i][1];
                wp[i].z = (float)jw.wp[i][2];
            }
            com_pack_waypoints(f, 1234, sc, wp);
            com_hexdump("", f, COM_FRAME_LEN);
            printf("     speed=%u cm/s  wp0=(%.6f,%.6f,%.6f)  wp4=(%.6f,%.6f,%.6f)\n",
                   (unsigned)sc, wp[0].x, wp[0].y, wp[0].z,
                   wp[4].x, wp[4].y, wp[4].z);
            printf("     11-12:speed  13-24:wp0  25-36:wp1  37-48:wp2  "
                   "49-60:wp3  61-72:wp4\n\n");
        } else {
            printf("     [跳过] 解析失败：%s\n\n", text ? err : "文件读不到");
        }
        free(text);
    } else {
        printf("==== 帧 2/4：航迹（未指定 --json，跳过）====\n\n");
    }

    printf("==== 帧 3/4：图像（scenario=%s）====\n", scen);
    make_box(0.0, scen, &box, &valid, &conf, NULL, NULL);
    /* none 场景下 box 未初始化，必须传 NULL 而不是 &box */
    com_pack_image(f, 1234, valid, conf, valid ? &box : NULL);
    com_hexdump("", f, COM_FRAME_LEN);
    if (valid) {
        printf("     valid=1 conf=%u  TL=(%d,%d) TR=(%d,%d) BR=(%d,%d) BL=(%d,%d)\n",
               (unsigned)conf, box.tl.x, box.tl.y, box.tr.x, box.tr.y,
               box.br.x, box.br.y, box.bl.x, box.bl.y);
    } else {
        printf("     valid=0（scenario=none），偏移 11 起全 0，本帧与帧 4 相同\n");
    }
    printf("     11:valid 12:conf(uint8 0-100 百分比) 13-28:四角 int16 29-72:pad\n\n");

    printf("==== 帧 4/4：图像（无目标心跳）====\n");
    com_pack_image(f, 1234, 0, 0, NULL);
    com_hexdump("", f, COM_FRAME_LEN);
    printf("     valid=0，偏移 11 起全 0\n");

    /* 自校验 */
    printf("\n==== 自校验 ====\n");
    com_pack_heartbeat(f, 1234, 0x0F, 42);
    printf("心跳帧 check = %s\n", com_err_str(com_check(f)));
    com_pack_image(f, 1234, 0, 0, NULL);
    printf("空图像帧 check = %s\n", com_err_str(com_check(f)));
}

/* ---------------- 参数 ---------------- */

static void usage(const char *prog)
{
    printf(
        "串口协议 v1.1 发送端测试程序\n"
        "\n"
        "用法: %s [选项]\n"
        "\n"
        "  -p, --port <dev>      串口设备（默认 %s）\n"
        "                        传 \"-\" 表示把二进制流写到 stdout\n"
        "  -b, --baud <n>        波特率（默认 %d）\n"
        "  -j, --json <path>     航迹 JSON（默认 %s）\n"
        "  -r, --rate <hz>       图像帧率（默认 %.1f）\n"
        "  -d, --duration <sec>  运行秒数，0 表示直到 Ctrl-C（默认 0）\n"
        "      --scenario <s>    motion | none | static-right | static-down | static-center\n"
        "      --video-drop <s>  运行 s 秒后模拟视频断流（停发图像帧、清 bit2/bit3）\n"
        "      --no-waypoint     不监听航迹 JSON\n"
        "      --wp-repeat <s>   每 s 秒无条件重发一轮航迹（内容不变也发，联调用）\n"
        "      --once            只生成各类帧各一帧并打印 HEX，不开串口，不跑线程\n"
        "      --quiet           不打印逐帧信息\n"
        "  -h, --help            显示本帮助\n"
        "\n"
        "示例:\n"
        "  %s --once -j ./test_waypoints.json        # 离线核对字节\n"
        "  %s                                     # 发到 /dev/ttyS9\n"
        "  %s -p - -d 5 > /tmp/stream.bin          # 抓二进制流\n"
        "  %s -j ./test_waypoints.json --wp-repeat 2   # 航迹每 2 秒重发一轮\n",
        prog, DEFAULT_PORT, DEFAULT_BAUD, DEFAULT_JSON, DEFAULT_RATE,
        prog, prog, prog, prog);
}

int main(int argc, char **argv)
{
    const char *port   = DEFAULT_PORT;
    const char *json   = DEFAULT_JSON;
    const char *scen   = "motion";
    int         baud   = DEFAULT_BAUD;
    double      rate   = DEFAULT_RATE;
    int         dur    = 0;
    int         vdrop  = -1;
    int         no_wp  = 0;
    int         once   = 0;
    int         wp_rep = 0;
    int         i;

    static const struct option opts[] = {
        { "port",        required_argument, NULL, 'p' },
        { "baud",        required_argument, NULL, 'b' },
        { "json",        required_argument, NULL, 'j' },
        { "rate",        required_argument, NULL, 'r' },
        { "duration",    required_argument, NULL, 'd' },
        { "scenario",    required_argument, NULL, 1001 },
        { "video-drop",  required_argument, NULL, 1002 },
        { "no-waypoint", no_argument,       NULL, 1003 },
        { "once",        no_argument,       NULL, 1004 },
        { "wp-repeat",   required_argument, NULL, 1005 },
        { "quiet",       no_argument,       NULL, 'q' },
        { "help",        no_argument,       NULL, 'h' },
        { NULL, 0, NULL, 0 }
    };

    while ((i = getopt_long(argc, argv, "p:b:j:r:d:qh", opts, NULL)) != -1) {
        switch (i) {
        case 'p': port  = optarg;        break;
        case 'b': baud  = atoi(optarg);  break;
        case 'j': json  = optarg;        break;
        case 'r': rate  = atof(optarg);  break;
        case 'd': dur   = atoi(optarg);  break;
        case 'q': g_verbose = 0;         break;
        case 1001: scen  = optarg;       break;
        case 1002: vdrop = atoi(optarg); break;
        case 1003: no_wp = 1;            break;
        case 1004: once  = 1;            break;
        case 1005: wp_rep = atoi(optarg); break;
        case 'h':
        default:
            usage(argv[0]);
            return (i == 'h') ? 0 : 1;
        }
    }
    if (rate <= 0.1 || rate > 1000.0) {
        rate = DEFAULT_RATE;
    }

    g_t0_us = mono_us();

    if (once) {
        run_once(json, scen, !no_wp);
        return 0;
    }

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    if (strcmp(port, "-") == 0) {
        /*
         * 保留真正的 stdout 用于写二进制，再把 stdout 重定向到 stderr，
         * 这样后面所有 printf 都不会污染帧数据流。
         */
        g_fd = dup(STDOUT_FILENO);
        if (g_fd < 0) {
            fprintf(stderr, "[ERR] dup: %s\n", strerror(errno));
            return 1;
        }
        if (dup2(STDERR_FILENO, STDOUT_FILENO) < 0) {
            fprintf(stderr, "[ERR] dup2: %s\n", strerror(errno));
            return 1;
        }
        g_verbose   = 0;
        fprintf(stderr, "[INFO] 二进制流走 stdout 原句柄，日志已改走 stderr\n");
    } else {
        g_fd = open_serial(port, baud);
        if (g_fd < 0) {
            return 1;
        }
        printf("[INFO] 串口已打开：%s @ %d bps\n", port, baud);
        printf("[INFO] 心跳线程 %d ms / 图像帧 %.1f Hz / 航迹连发 %d 帧\n",
               COM_HB_PERIOD_MS, rate, COM_WP_BURST);
        if (!no_wp) {
            printf("[INFO] 监听航迹 JSON：%s\n", json);
        }
        if (!no_wp && wp_rep > 0) {
            printf("[INFO] 航迹每 %d 秒无条件重发 %d 帧（联调模式，不依赖内容变化）\n",
                   wp_rep, COM_WP_BURST);
        }
    }

    /* 首次同步读一次航迹（若有） */
    if (!no_wp) {
        poll_waypoints(json, 0);
    }

    /* 心跳线程 */
    hb_ctx hb;
    pthread_t tid;
    memset(&hb, 0, sizeof(hb));
    hb.seq = 0;
    if (pthread_create(&tid, NULL, heartbeat_thread, &hb) != 0) {
        fprintf(stderr, "[ERR] 创建心跳线程失败\n");
        return 1;
    }

    /* 主循环 */
    {
        int64_t t_start   = mono_us();
        int64_t img_period = (int64_t)(1000000.0 / rate);
        int64_t next_img  = t_start;
        int64_t next_json = t_start;
        int64_t next_stat = t_start + 1000000;
        int64_t next_drop = (vdrop >= 0) ? t_start + (int64_t)vdrop * 1000000 : -1;
        int64_t next_wp_rep = t_start + (wp_rep > 0 ? (int64_t)wp_rep * 1000000 : 0);
        unsigned long n_img = 0, n_wp = 0;
        uint8_t f[COM_FRAME_LEN];
        double t_sec;
        int video_on = 1;

        printf("[INFO] 开始发送，Ctrl-C 停止\n");

        while (!g_stop) {
            int64_t now = mono_us();

            /* 图像帧（即使 video_on 已关，时间轴也照常推进，避免忙等） */
            if (now >= next_img) {
                if (video_on) {
                    com_box box;
                    uint8_t valid, conf;
                    double w, h;

                    t_sec = (double)(now - t_start) / 1000000.0;
                    make_box(t_sec, scen, &box, &valid, &conf, &w, &h);
                    com_pack_image(f, now_ms(), valid, conf, valid ? &box : NULL);
                    if (g_fd >= 0) {
                        pthread_mutex_lock(&g_wr_lock);
                        write_all(g_fd, f, COM_FRAME_LEN, 1);
                        pthread_mutex_unlock(&g_wr_lock);
                    }
                    if (valid) {
                        g_status |= COM_ST_TARGET_PRESENT;
                    } else {
                        g_status &= (uint8_t)~COM_ST_TARGET_PRESENT;
                    }
                    if (g_verbose && valid) {
                        printf("[IMG] t=%.2fs valid=1 conf=%u TL=(%d,%d) BR=(%d,%d) w=%.0f\n",
                               t_sec, (unsigned)conf, box.tl.x, box.tl.y,
                               box.br.x, box.br.y, w);
                    } else if (g_verbose) {
                        printf("[IMG] t=%.2fs valid=0（无目标）\n", t_sec);
                    }
                    n_img++;
                }
                next_img += img_period;
                if (next_img < now) {
                    next_img = now + img_period;
                }
            }

            /* 航迹轮询 */
            if (!no_wp && now >= next_json) {
                if (poll_waypoints(json, 0)) {
                    n_wp++;
                }
                next_json += 200000;
                if (next_json < now) {
                    next_json = now + 200000;
                }
            }

            /* 航迹周期性无条件重发（联调用，内容不变也发） */
            if (!no_wp && wp_rep > 0 && now >= next_wp_rep) {
                if (poll_waypoints(json, 1)) {
                    n_wp++;
                }
                next_wp_rep += (int64_t)wp_rep * 1000000;
                if (next_wp_rep < now) {
                    next_wp_rep = now + (int64_t)wp_rep * 1000000;
                }
            }

            /* 模拟视频断流 */
            if (next_drop > 0 && now >= next_drop) {
                video_on = 0;
                g_status &= (uint8_t)~COM_ST_VIDEO_VALID;
                g_status &= (uint8_t)~COM_ST_TARGET_PRESENT;
                printf("[SIM] 模拟视频断流：停发图像帧，status.bit2/bit3 已清 0（心跳继续）\n");
                next_drop = -1;
            }

            /* 统计 */
            if (now >= next_stat) {
                printf("[STAT] 已发 图像%lu 帧 | 航迹%lu 轮 | 心跳%u 帧 | status=0x%02X\n",
                       n_img, n_wp, (unsigned)hb.sent, (unsigned)g_status);
                n_img = 0;
                n_wp  = 0;
                next_stat += 1000000;
                if (next_stat < now) {
                    next_stat = now + 1000000;
                }
            }

            /* 结束条件 */
            if (dur > 0 && (now - t_start) >= (int64_t)dur * 1000000) {
                break;
            }

            {
                /* 只考虑"未来"的时点，且一定有 200ms 上限，避免忙等 */
                int64_t wake = now + 200000;

                if (next_img > now && next_img < wake) {
                    wake = next_img;
                }
                if (!no_wp && next_json > now && next_json < wake) {
                    wake = next_json;
                }
                if (next_stat > now && next_stat < wake) {
                    wake = next_stat;
                }
                if (next_drop > now && next_drop < wake) {
                    wake = next_drop;
                }
                sleep_until_us(wake);
            }
        }
    }

    g_stop = 1;
    pthread_join(tid, NULL);

    if (g_fd >= 0) {
        close(g_fd);
    }
    printf("\n[INFO] 已停止\n");
    return 0;
}
