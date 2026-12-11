// SPDX-License-Identifier: GPL-2.0-only
/*
 * msm_bus bandwidth votes on the interconnect framework.
 *
 * camera_v2 votes through msm_bus clients made from static tables that name
 * no device. A driver that has the interconnect path of a client hands it
 * over by the name of the table (camv2_bus_add_path()); the votes of that
 * client then go to the path, with the bandwidth of the first vector of the
 * use case, in bytes per second as msm_bus took it. A client without a path
 * keeps working and votes nothing.
 *
 * Copyright (c) 2026, hiru <rlawoehd187@naver.com>
 */

#include <linux/interconnect.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/string.h>
#include <linux/msm-bus.h>

#define CAMV2_MAX_BUS	8

static struct camv2_bus {
	const char *name;
	struct icc_path *path;
	struct msm_bus_scale_pdata *pdata;
} camv2_buses[CAMV2_MAX_BUS];

static DEFINE_MUTEX(camv2_bus_lock);

static struct camv2_bus *camv2_bus_find(const char *name)
{
	int i;

	for (i = 0; i < CAMV2_MAX_BUS; i++)
		if (camv2_buses[i].name && name &&
		    !strcmp(camv2_buses[i].name, name))
			return &camv2_buses[i];
	return NULL;
}

static struct camv2_bus *camv2_bus_get(const char *name)
{
	struct camv2_bus *bus = camv2_bus_find(name);
	int i;

	if (bus)
		return bus;
	for (i = 0; i < CAMV2_MAX_BUS; i++) {
		if (!camv2_buses[i].name) {
			camv2_buses[i].name = name;
			return &camv2_buses[i];
		}
	}
	return NULL;
}

/* The first path given for a name serves it: both VFEs give the same one */
void camv2_bus_add_path(const char *name, struct icc_path *path)
{
	struct camv2_bus *bus;

	if (IS_ERR_OR_NULL(path))
		return;

	mutex_lock(&camv2_bus_lock);
	bus = camv2_bus_get(name);
	if (bus && !bus->path)
		bus->path = path;
	mutex_unlock(&camv2_bus_lock);
}
EXPORT_SYMBOL_GPL(camv2_bus_add_path);

uint32_t msm_bus_scale_register_client(struct msm_bus_scale_pdata *pdata)
{
	struct camv2_bus *bus;
	uint32_t cl = 0;

	if (!pdata)
		return 0;

	mutex_lock(&camv2_bus_lock);
	bus = camv2_bus_get(pdata->name);
	if (bus) {
		bus->pdata = pdata;
		cl = bus - camv2_buses + 1;
	}
	mutex_unlock(&camv2_bus_lock);

	/* Out of slots: a client that votes nothing, as before */
	return cl ? cl : CAMV2_MAX_BUS + 1;
}
EXPORT_SYMBOL_GPL(msm_bus_scale_register_client);

int msm_bus_scale_client_update_request(uint32_t cl, unsigned int index)
{
	struct msm_bus_vectors *v;
	struct camv2_bus *bus;
	int ret = 0;

	if (!cl || cl > CAMV2_MAX_BUS)
		return 0;

	mutex_lock(&camv2_bus_lock);
	bus = &camv2_buses[cl - 1];
	if (bus->path && bus->pdata && index < bus->pdata->num_usecases &&
	    bus->pdata->usecase[index].num_paths > 0) {
		v = &bus->pdata->usecase[index].vectors[0];
		ret = icc_set_bw(bus->path, div_u64(v->ab, 1000),
				 div_u64(v->ib, 1000));
	}
	mutex_unlock(&camv2_bus_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(msm_bus_scale_client_update_request);

void msm_bus_scale_unregister_client(uint32_t cl)
{
	struct camv2_bus *bus;

	if (!cl || cl > CAMV2_MAX_BUS)
		return;

	mutex_lock(&camv2_bus_lock);
	bus = &camv2_buses[cl - 1];
	if (bus->path)
		icc_set_bw(bus->path, 0, 0);
	bus->pdata = NULL;
	mutex_unlock(&camv2_bus_lock);
}
EXPORT_SYMBOL_GPL(msm_bus_scale_unregister_client);
