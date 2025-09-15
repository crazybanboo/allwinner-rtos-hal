ifeq ($(CONFIG_DRIVERS_DMA), y)

ifeq ($(CONFIG_DRIVERS_NDMA), y)
obj-y += hal_ndma.o
else
obj-y += hal_dma.o
endif

ifeq ($(CONFIG_COMPONENTS_PM), y)
CFLAGS += -Icomponents/common/aw/pm/include/
endif

endif
