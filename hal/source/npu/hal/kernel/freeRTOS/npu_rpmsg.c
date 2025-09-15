#include <hal_osal.h>
#include <hal_sem.h>
#include <hal_cache.h>
#include <hal_msgbox.h>
#include <openamp/sunxi_helper/openamp.h>
#include <sys/time.h>

#include "../gc_vip_kernel_port.h"
#include "../gc_vip_kernel.h"
#include "npu_rpmsg.h"

#define RPMSG_SERVICE_NAME		"sunxi,npu0_rpmsg"

struct rpmsg_npu_private {
	int status;
	struct rpmsg_endpoint *ept;
};

struct rpmsg_npu_private npu_private;

/* melis get linux data. */
static int rpmsg_ept_callback(struct rpmsg_endpoint *ept, void *data,
		size_t len, uint32_t src, void *priv)
{
	unsigned int *p = (unsigned int *)data;
	vip_status_e status = VIP_SUCCESS;
	void *restore_data;

	restore_data = (void *)p[1];

	/*p[len] = '\0';*/

	// PRINTK_D("melis get data(%d):%s\n", len, p);
    PRINTK_D("msg[0]: %u\n", p[0]);
    PRINTK_D("msg[1]: %p\n", (void *)restore_data);

	status = gckvip_kernel_call(p[0], restore_data);

	return status;
}

/* melis release rpmsg call. */
static void rpmsg_unbind_callback(struct rpmsg_endpoint *ept)
{
	//struct rpmsg_demo_private *demo_priv = ept->priv;

	PRINTK_D("Remote endpoint is destroyed\n");
}

/* melis send data to linux. */
int rpmsg_deinterlace_remote_call(void *data, int len)
{
	int ret = 0;

	if (!npu_private.ept) {
		PRINTK_D("linux no ok trying to resigter \n");
		if (!npu_private.ept)
			return 0;
	}

	ret = openamp_rpmsg_send(npu_private.ept, data, len);
	if (ret < len) {
		PRINTK_D("%s rpmsg sent fail, cmd is %d\r\n", __FUNCTION__, *((unsigned int *)data + 0));
		ret = -1;
	}

	PRINTK_D("%s ok\n", __FUNCTION__);
	return ret;
}


/* rpmsg init, init behind melis openamp_init. */
int npu_preview_enhancer_rpmsg_init(void)
{
	struct rpmsg_endpoint *ept;

	PRINTK_D("init deinterlace rpmsg \n");

	if (npu_private.ept != NULL) {
		PRINTK_D("rpmsg already init \n");
		return -1;
	}

	ept = openamp_ept_open(RPMSG_SERVICE_NAME, 0, RPMSG_ADDR_ANY, RPMSG_ADDR_ANY,
					&npu_private, rpmsg_ept_callback, rpmsg_unbind_callback);
	if (ept == NULL) {
		PRINTK_D("Failed to Create Endpoint\r\n");
		return -1;
	}

	npu_private.ept = ept;

	PRINTK_D("%s ok\r\n", __FUNCTION__);
	return 0;
}
