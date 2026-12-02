# 串口协议 v1.1 测试程序
# 编译: make          清理: make clean
# 自检: make test     （C 实现与 Python 参考实现逐字节比对）

CC      ?= gcc
CFLAGS  ?= -O2 -g -Wall -Wextra -std=gnu99 -pthread
LDLIBS  ?= -lm

TARGETS  = tx_test rx_mon

all: $(TARGETS)

tx_test: tx_test.c com_proto.c com_proto.h json_lite.c json_lite.h
	$(CC) $(CFLAGS) -o $@ tx_test.c com_proto.c json_lite.c $(LDLIBS)

rx_mon: rx_mon.c com_proto.c com_proto.h
	$(CC) $(CFLAGS) -o $@ rx_mon.c com_proto.c $(LDLIBS)

# 参考实现对拍：C 输出 vs 独立 Python 实现
test: tx_test
	./tx_test --once -j ./test_waypoints.json > .once.txt
	python3 ref_frames.py ./test_waypoints.json --diff .once.txt
	@rm -f .once.txt

clean:
	rm -f $(TARGETS) *.o .once.txt

.PHONY: all clean test
