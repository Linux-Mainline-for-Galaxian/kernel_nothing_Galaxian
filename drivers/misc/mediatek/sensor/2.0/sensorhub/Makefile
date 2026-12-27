ccflags-y += -I$(srctree)/drivers/misc/mediatek/sensor/2.0/core
ccflags-y += -I$(srctree)/drivers/misc/mediatek/sensor/2.0/sensorhub
ccflags-y += -I$(srctree)/drivers/misc/mediatek/scp/include

obj-$(CONFIG_MTK_SENSORHUB) += sensorhub.o
sensorhub-objs += tiny_crc8.o ready.o ipi_comm.o sensor_comm.o sensor_list.o
sensorhub-objs += transceiver.o share_memory.o timesync.o debug.o custom_cmd.o sensor_freq.o
