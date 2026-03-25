# Cross-compile against Duo S kernel headers
# Usage: make KDIR=/path/to/duo-buildroot-sdk-v2/linux_5.10 CROSS_COMPILE=riscv64-unknown-linux-musl-

obj-m := kvmvideo.o

KDIR ?= /lib/modules/$(shell uname -r)/build
CROSS_COMPILE ?=

all:
	$(MAKE) -C $(KDIR) M=$(PWD) ARCH=riscv CROSS_COMPILE=$(CROSS_COMPILE) modules

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
