// SPDX-License-Identifier: GPL-2.0-only
/*
 * The dcpexpert endpoint (0x22): sets a property on the DCP's DCPExpert, as
 * macOS's AFK forwards one set on its "dcpexpert-service" nub.
 *
 * In 27.2's firmware (rda t603xdcp_272) an EPIC command 0x43 on this
 * endpoint's service reaches the AFK base handler (0x1747CC, case 0x43:
 * {le32 key length, key, OSSerializeBinary value}), which calls the client's
 * setProperty (0x175A58). That forwards it to the client's provider,
 * DCPExpert (every command the client handles casts its provider to
 * DCPExpert), whose setProperty (0x16B874 -> 0x167A64) stores it and
 * messages its clients 0x40004001 with the key. AppleDCPDisplayService
 * (0x2CE988) reloads the FDR data the key names: for "display-data-adcl"
 * the panel's DisplayDataBlockParser (0x29F654 -> 0x1A2580).
 */

#include <linux/completion.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "afk.h"
#include "dcp.h"
#include "dcp-internal.h"

#define DCPEXPERT_SET_PROPERTY	0x43

/* OSSerializeBinary: the signature, then an OSData that ends the stream */
#define OSSERIALIZE_SIGNATURE	0x000000d3
#define OSSERIALIZE_DATA	0x0a000000
#define OSSERIALIZE_END		0x80000000
#define OSSERIALIZE_LEN_MAX	0x00ffffff

static void dcpexpert_init(struct apple_epic_service *service, const char *name,
			   const char *class, s64 unit)
{
	struct apple_dcp *dcp = service->ep->dcp;

	dcp->dcpexpert_service = service;
	complete_all(&dcp->dcpexpert_ready);
}

/* the service's name is not traced: macOS's AppleDCPExpert matches the first */
static const struct apple_epic_service_ops dcpexpertep_ops[] = {
	{
		.name = "dcpexpert-service",
		.init = dcpexpert_init,
	},
	{
		.name = "DCPExpertEPClient",
		.init = dcpexpert_init,
	},
	{
		.name = "DCPExpert",
		.init = dcpexpert_init,
	},
	{}
};

int dcpexpertep_init(struct apple_dcp *dcp)
{
	init_completion(&dcp->dcpexpert_ready);
	dcp->dcpexpertep = afk_init(dcp, DCP_EXPERT_ENDPOINT, dcpexpertep_ops);
	if (IS_ERR(dcp->dcpexpertep)) {
		int ret = PTR_ERR(dcp->dcpexpertep);

		dcp->dcpexpertep = NULL;
		return ret;
	}
	return afk_start(dcp->dcpexpertep);
}

/*
 * Sets DCPExpert's property key to an OSData of len bytes and waits for the
 * DCP's answer, which comes once its clients have handled the key. Sleeps.
 */
int dcpexpert_set_data(struct apple_dcp *dcp, const char *key,
		       const void *data, size_t len, u32 *retcode)
{
	size_t klen = ALIGN(strlen(key) + 1, 4);
	size_t plen = 4 + klen + 8 + ALIGN(len, 4);
	u8 *p;
	int ret;

	if (!dcp->dcpexpert_service)
		return -ENODEV;
	if (klen > 0x40 || len > OSSERIALIZE_LEN_MAX)
		return -EINVAL;

	p = kvzalloc(plen, GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	put_unaligned_le32(klen, p);
	memcpy(p + 4, key, strlen(key));
	put_unaligned_le32(OSSERIALIZE_SIGNATURE, p + 4 + klen);
	put_unaligned_le32(OSSERIALIZE_END | OSSERIALIZE_DATA | len,
			   p + 4 + klen + 4);
	memcpy(p + 4 + klen + 8, data, len);

	ret = afk_send_command(dcp->dcpexpert_service, DCPEXPERT_SET_PROPERTY,
			       p, plen, NULL, 0x10, retcode);
	kvfree(p);
	return ret;
}
