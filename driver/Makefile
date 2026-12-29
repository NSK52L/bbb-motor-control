# Build on the BBB (needs the headers of the running kernel): make
obj-m += speed_measure.o
KDIR ?= /lib/modules/$(shell uname -r)/build

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules
	dtc -@ -I dts -O dtb -o SpeedMmeas.dtbo SpeedMmeas.dts

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean
	rm -f SpeedMmeas.dtbo
