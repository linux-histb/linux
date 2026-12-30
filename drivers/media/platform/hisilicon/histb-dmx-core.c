// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon HiSTB transport stream demultiplexer core platform driver,
 * DVB adapter/frontend registration, DMA allocation, and PM.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/reset.h>
#include <linux/slab.h>

#include <media/hi3130.h>
#include <media/mxl214.h>

#include "histb-dmx-internal.h"

static void histb_dmx_free_context(struct kref *ref)
{
	struct histb_dmx *dmx = container_of(ref, struct histb_dmx, ref);

	put_device(dmx->dev);
	kfree(dmx);
}

void histb_dmx_put_context(void *data)
{
	struct histb_dmx *dmx = data;

	kref_put(&dmx->ref, histb_dmx_free_context);
}

DVB_DEFINE_MOD_OPT_ADAPTER_NR(adapter_nr);

static int histb_dmx_parse_mode(struct device *dev, struct device_node *np,
				struct histb_dmx_input *input)
{
	const char *mode;
	int ret;

	ret = of_property_read_string(np, "hisilicon,ts-mode", &mode);
	if (ret)
		return dev_err_probe(dev, ret, "%pOF: missing TS mode\n", np);

	if (!strcmp(mode, "parallel-valid"))
		input->mode = HISTB_TS_PARALLEL_VALID;
	else if (!strcmp(mode, "parallel-nosync-188"))
		input->mode = HISTB_TS_PARALLEL_NOSYNC_188;
	else if (!strcmp(mode, "parallel-nosync-204"))
		input->mode = HISTB_TS_PARALLEL_NOSYNC_204;
	else if (!strcmp(mode, "parallel-nosync-auto"))
		input->mode = HISTB_TS_PARALLEL_NOSYNC_AUTO;
	else if (!strcmp(mode, "serial-sync"))
		input->mode = HISTB_TS_SERIAL_SYNC;
	else if (!strcmp(mode, "serial-nosync"))
		input->mode = HISTB_TS_SERIAL_NOSYNC_MODE;
	else if (!strcmp(mode, "serial-nosync-novalid"))
		input->mode = HISTB_TS_SERIAL_NOSYNC_NOVALID_MODE;
	else
		return dev_err_probe(dev, -EINVAL, "%pOF: invalid TS mode %s\n",
				     np, mode);

	input->clock_inverted = of_property_read_bool(np, "hisilicon,clock-inverted");
	input->legacy_ts_tuning =
		of_property_read_bool(np, "hisilicon,cv200-legacy-ts-tuning");
	input->hardware_pid_filtering =
		of_property_read_bool(np, "hisilicon,hardware-pid-filtering");
	input->serial_data_line = 0;
	of_property_read_u32(np, "hisilicon,serial-data-line",
			     &input->serial_data_line);

	return 0;
}

static int histb_dmx_alloc_dma(struct histb_dmx_input *input)
{
	struct device *dev = input->dmx->dev;
	unsigned int i;

	input->block_count = input->legacy_ts_tuning ?
		HISTB_TS_LEGACY_BLOCK_COUNT : HISTB_TS_DEFAULT_BLOCK_COUNT;
	input->fq_depth = input->block_count + 1;
	input->oq_depth = input->block_count;

	for (i = 0; i < input->block_count; i++) {
		struct histb_ts_buffer *buffer = &input->buffers[i];

		buffer->cpu = dmam_alloc_coherent(dev, HISTB_TS_BLOCK_SIZE,
						  &buffer->dma, GFP_KERNEL);
		if (!buffer->cpu)
			return -ENOMEM;
	}

	input->fq_desc = dmam_alloc_coherent(dev,
					     sizeof(*input->fq_desc) * input->fq_depth,
					     &input->fq_dma, GFP_KERNEL);
	if (!input->fq_desc)
		return -ENOMEM;

	input->oq_desc = dmam_alloc_coherent(dev,
					     sizeof(*input->oq_desc) * input->oq_depth,
					     &input->oq_dma, GFP_KERNEL);
	if (!input->oq_desc)
		return -ENOMEM;

	return 0;
}

static void histb_dmx_put_i2c_client(void *data)
{
	struct i2c_client *client = data;

	put_device(&client->dev);
}

static void histb_dmx_release_frontend(struct dvb_frontend *frontend)
{
	struct histb_dmx_input *input =
		container_of(frontend->dvb, struct histb_dmx_input, adapter);
	struct histb_dmx *dmx = input->dmx;
	void (*release)(struct dvb_frontend *) = input->frontend_release;

#ifdef CONFIG_MEDIA_ATTACH
	/* The core puts this wrapper after it returns, not the provider. */
	__module_get(THIS_MODULE);
#endif
	input->frontend_release = NULL;
	frontend->ops.release = release;
	if (release) {
		release(frontend);
		dvb_detach(release);
	}
	/* The provider may have freed frontend; do not access it again. */
	histb_dmx_put_context(dmx);
}

static void histb_dmx_put_frontend(void *data)
{
	struct histb_dmx_input *input = data;

	if (input->frontend) {
		dvb_frontend_detach(input->frontend);
		input->frontend = NULL;
	}
}

static int histb_dmx_parse_frontend(struct histb_dmx_input *input,
				    struct device_node *np)
{
	struct device *dev = input->dmx->dev;
	struct device_node *endpoint;
	struct device_node *frontend_node;
	struct device_node *remote_endpoint;
	struct i2c_client *client;
	struct dvb_frontend *frontend;
	struct of_endpoint remote = { };
	bool is_hi3130;
	int ret;

	endpoint = of_graph_get_next_endpoint(np, NULL);
	if (!endpoint)
		return 0;

	remote_endpoint = of_graph_get_remote_endpoint(endpoint);
	of_node_put(endpoint);
	if (!remote_endpoint)
		return dev_err_probe(dev, -EINVAL,
				     "%pOF: missing remote frontend endpoint\n", np);

	ret = of_graph_parse_endpoint(remote_endpoint, &remote);
	frontend_node = of_graph_get_port_parent(remote_endpoint);
	of_node_put(remote_endpoint);
	if (ret || !frontend_node) {
		of_node_put(frontend_node);
		return dev_err_probe(dev, ret ? ret : -EINVAL,
				     "%pOF: invalid remote frontend endpoint\n",
				     np);
	}

	is_hi3130 = of_device_is_compatible(frontend_node, "hisilicon,hi3130");
	if (!is_hi3130 &&
	    !of_device_is_compatible(frontend_node, "maxlinear,mxl214")) {
		ret = dev_err_probe(dev, -ENODEV,
				    "%pOF: unsupported frontend %pOF\n",
				    np, frontend_node);
		of_node_put(frontend_node);
		return ret;
	}

	client = of_find_i2c_device_by_node(frontend_node);
	of_node_put(frontend_node);
	if (!client)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "%pOF: frontend device is not ready\n", np);
	if (!device_link_add(dev, &client->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		put_device(&client->dev);
		return -ENOMEM;
	}

	frontend = is_hi3130 ? hi3130_get_frontend(client, remote.port) :
			     mxl214_get_frontend(client, remote.port);
	if (IS_ERR(frontend)) {
		ret = dev_err_probe(dev, PTR_ERR(frontend),
				    "%pOF: frontend channel %u is not ready\n",
				    np, remote.port);
		put_device(&client->dev);
		return ret;
	}
	frontend->dvb = &input->adapter;
	input->frontend_release = frontend->ops.release;
	frontend->ops.release = histb_dmx_release_frontend;
	kref_get(&input->dmx->ref);
	input->frontend_client = client;
	input->frontend = frontend;
	ret = devm_add_action_or_reset(dev, histb_dmx_put_i2c_client, client);
	if (ret) {
		dvb_frontend_detach(input->frontend);
		input->frontend = NULL;
		return ret;
	}
	ret = devm_add_action_or_reset(dev, histb_dmx_put_frontend, input);
	if (ret)
		return ret;

	return 0;
}

static void histb_dmx_unregister_input(struct histb_dmx_input *input)
{
	if (input->frontend_registered) {
		dvb_unregister_frontend(input->frontend);
		input->frontend_registered = false;
		dvb_frontend_detach(input->frontend);
		input->frontend = NULL;
	}
	histb_dmx_put_frontend(input);
	if (input->dmxdev_registered)
		dvb_dmxdev_release(&input->dmxdev);
	if (input->mem_frontend_registered)
		input->demux.dmx.remove_frontend(&input->demux.dmx,
						  &input->mem_frontend);
	if (input->hw_frontend_registered)
		input->demux.dmx.remove_frontend(&input->demux.dmx,
						  &input->hw_frontend);
	while (input->ca_registered) {
		input->ca_registered--;
		dvb_unregister_device(input->ca_devs[input->ca_registered]);
	}
	if (input->demux_registered)
		dvb_dmx_release(&input->demux);
	if (input->adapter_registered)
		dvb_unregister_adapter(&input->adapter);
}

static int histb_dmx_register_input(struct histb_dmx_input *input)
{
	struct device *dev = input->dmx->dev;
	unsigned int aliases = 0;
	unsigned int id;
	int ret;

	snprintf(input->adapter_name, sizeof(input->adapter_name),
		 "HiSilicon HiSTB TS input %u", input->port);
	ret = dvb_register_adapter(&input->adapter, input->adapter_name,
				   THIS_MODULE, dev, adapter_nr);
	if (ret < 0)
		return ret;
	input->adapter_registered = true;
	input->adapter.priv = input;

	/*
	 * ALL_TS bypasses descrambling. On PID-filtered inputs, Tvheadend
	 * uses the adapter number to pick the matching OSCam CA alias.
	 */
	if (input->dmx->soc->has_advca && input->hardware_pid_filtering)
		aliases = HISTB_DMX_CA_ALIASES;
	for (id = 0; id < aliases; id++) {
		ret = dvb_register_device(&input->adapter,
					  &input->ca_devs[id],
					  &histb_dmx_ca_device, input,
					  DVB_DEVICE_CA, 0);
		if (ret)
			goto error;
		input->ca_registered++;
	}

	input->demux.dmx.capabilities = DMX_TS_FILTERING |
					DMX_SECTION_FILTERING |
					DMX_MEMORY_BASED_FILTERING;
	input->demux.priv = input;
	input->demux.filternum = HISTB_DMX_MAX_FILTERS;
	input->demux.feednum = HISTB_DMX_MAX_FILTERS;
	input->demux.start_feed = histb_dmx_start_feed;
	input->demux.stop_feed = histb_dmx_stop_feed;

	ret = dvb_dmx_init(&input->demux);
	if (ret)
		goto error;
	input->demux_registered = true;
	input->demux.dmx.connect_frontend = histb_dmx_connect_frontend;
	input->demux.dmx.disconnect_frontend = histb_dmx_disconnect_frontend;

	if (input->ram) {
		input->demux.dmx.write = histb_dmx_ram_write;
		input->hw_frontend.source = DMX_MEMORY_FE;
	} else {
		input->mem_frontend.source = DMX_MEMORY_FE;
		ret = input->demux.dmx.add_frontend(&input->demux.dmx,
						    &input->mem_frontend);
		if (ret)
			goto error;
		input->mem_frontend_registered = true;
		input->hw_frontend.source = DMX_FRONTEND_0;
	}

	ret = input->demux.dmx.add_frontend(&input->demux.dmx,
					    &input->hw_frontend);
	if (ret)
		goto error;
	input->hw_frontend_registered = true;

	ret = input->demux.dmx.connect_frontend(&input->demux.dmx,
						&input->hw_frontend);
	if (ret)
		goto error;

	input->dmxdev.filternum = HISTB_DMX_MAX_FILTERS;
	input->dmxdev.demux = &input->demux.dmx;
	ret = dvb_dmxdev_init(&input->dmxdev, &input->adapter);
	if (ret)
		goto error;
	input->dmxdev_registered = true;

	if (input->frontend) {
		ret = dvb_register_frontend(&input->adapter, input->frontend);
		if (ret)
			goto error;
		input->frontend_registered = true;
	}

	return 0;

error:
	/* Probe unwind fences IRQs and stops streams before unregistering. */
	return ret;
}

static void histb_dmx_setup_input(struct histb_dmx *dmx, unsigned int port)
{
	struct histb_dmx_input *input = &dmx->inputs[port];

	input->dmx = dmx;
	input->port = port;
	input->fq_id = HISTB_FQ_REC_BASE + port;
	input->oq_id = port;
	input->rec_id = port;
	memset(input->ca_pid_slot, -1, sizeof(input->ca_pid_slot));
	memset(input->ca_slot_hw, -1, sizeof(input->ca_slot_hw));
	mutex_init(&input->lock);
}

static int histb_dmx_parse_inputs(struct histb_dmx *dmx)
{
	struct device *dev = dmx->dev;
	struct device_node *child;

	for_each_available_child_of_node(dev->of_node, child) {
		struct histb_dmx_input *input;
		char clk_name[8];
		u32 port;
		int ret;

		ret = of_property_read_u32(child, "reg", &port);
		if (ret || port >= dmx->soc->inputs) {
			ret = dev_err_probe(dev, ret ? ret : -EINVAL,
					    "%pOF: invalid input number\n", child);
			of_node_put(child);
			return ret;
		}

		input = &dmx->inputs[port];
		if (input->dmx) {
			ret = dev_err_probe(dev, -EINVAL,
					    "%pOF: duplicate input %u\n",
					    child, port);
			of_node_put(child);
			return ret;
		}

		histb_dmx_setup_input(dmx, port);

		ret = histb_dmx_parse_mode(dev, child, input);
		if (ret) {
			of_node_put(child);
			return ret;
		}
		if (!dmx->soc->has_advca && (input->legacy_ts_tuning ||
					     input->hardware_pid_filtering)) {
			of_node_put(child);
			return dev_err_probe(dev, -EINVAL, "unsupported TS input options\n");
		}
		ret = histb_dmx_parse_frontend(input, child);
		if (ret) {
			of_node_put(child);
			return ret;
		}

		snprintf(clk_name, sizeof(clk_name), "tsi%u", port);
		input->clk = devm_clk_get(dev, clk_name);
		if (IS_ERR(input->clk)) {
			ret = dev_err_probe(dev, PTR_ERR(input->clk),
					    "failed to get %s clock\n", clk_name);
			of_node_put(child);
			return ret;
		}

		ret = clk_set_phase(input->clk,
				    input->clock_inverted ? 180 : 0);
		if (ret) {
			ret = dev_err_probe(dev, ret,
					    "failed to set %s phase\n", clk_name);
			of_node_put(child);
			return ret;
		}

		ret = histb_dmx_alloc_dma(input);
		if (ret) {
			ret = dev_err_probe(dev, ret,
					    "failed to allocate input %u DMA\n",
					    port);
			of_node_put(child);
			return ret;
		}

		dmx->input_count++;
	}

	if (!dmx->input_count) {
		struct histb_dmx_input *input = &dmx->inputs[0];
		int ret;

		if (!dmx->soc->has_ram_input)
			return dev_err_probe(dev, -ENODEV, "no enabled TS inputs\n");
		histb_dmx_setup_input(dmx, 0);
		input->hardware_pid_filtering = true;
		ret = histb_dmx_ram_alloc(input);
		if (ret)
			return ret;
		ret = histb_dmx_alloc_dma(input);
		if (ret)
			return ret;
		dmx->input_count = 1;
	}

	return 0;
}

static void histb_dmx_disable_clocks(struct histb_dmx *dmx)
{
	int port;

	if (!dmx->clocks_enabled)
		return;
	dmx->clocks_enabled = false;
	for (port = HISTB_DMX_MAX_INPUTS - 1; port >= 0; port--)
		if (dmx->inputs[port].clk)
			clk_disable_unprepare(dmx->inputs[port].clk);
	clk_bulk_disable_unprepare(ARRAY_SIZE(dmx->core_clks),
				   dmx->core_clks);
}

static int histb_dmx_enable_clocks(struct histb_dmx *dmx)
{
	unsigned int port;
	int ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(dmx->core_clks),
				      dmx->core_clks);
	if (ret)
		return ret;

	for (port = 0; port < HISTB_DMX_MAX_INPUTS; port++) {
		if (!dmx->inputs[port].clk)
			continue;

		ret = clk_prepare_enable(dmx->inputs[port].clk);
		if (ret)
			goto disable_inputs;
	}

	dmx->clocks_enabled = true;
	return 0;

disable_inputs:
	while (port--)
		if (dmx->inputs[port].clk)
			clk_disable_unprepare(dmx->inputs[port].clk);
	clk_bulk_disable_unprepare(ARRAY_SIZE(dmx->core_clks),
				   dmx->core_clks);

	return ret;
}

/* Reclaim quarantined slots after reset while preserving live bindings. */
static void histb_dmx_reset_faults(struct histb_dmx *dmx)
{
	unsigned int id, port;

	mutex_lock(&dmx->ca_lock);
	dmx->clear_engine_faulted = false;
	bitmap_andnot(dmx->ca_slots, dmx->ca_slots, dmx->ca_slots_quarantined,
		      HISTB_DMX_CA_SLOTS);
	bitmap_zero(dmx->ca_slots_quarantined, HISTB_DMX_CA_SLOTS);
	for (id = 0; id < HISTB_DMX_HW_CHANNELS; id++) {
		struct histb_dmx_channel *channel = &dmx->channels[id];

		if (channel->used && !channel->refs)
			memset(channel, 0, sizeof(*channel));
	}
	mutex_unlock(&dmx->ca_lock);

	for (port = 0; port < HISTB_DMX_MAX_INPUTS; port++) {
		struct histb_dmx_input *input = &dmx->inputs[port];

		if (!input->dmx)
			continue;
		mutex_lock(&input->lock);
		input->flush_faulted = false;
		/* A hardware reset can only restore a complete set of bindings. */
		if ((input->feed_count && input->bound_feed_count == input->feed_count) ||
		    !histb_dmx_has_active_readers(input))
			input->queue_faulted = false;
		input->queue_recovery_attempts = 0;
		mutex_unlock(&input->lock);
	}
}

static int histb_dmx_hw_initialize(struct histb_dmx *dmx)
{
	u32 status;
	unsigned int port;
	int ret;

	ret = reset_control_assert(dmx->reset);
	if (ret)
		return ret;
	udelay(1);
	ret = reset_control_deassert(dmx->reset);
	if (ret)
		return ret;

	if (dmx->soc->has_power_control) {
		u32 pwr = GK6323_DMX_POWER_DEFAULT;

		for (port = 0; port < HISTB_DMX_MAX_INPUTS; port++)
			if (dmx->inputs[port].clk) {
				pwr |= GK6323_DMX_CLK_DVB;
				break;
			}
		histb_dmx_update_bits(dmx, GK6323_DMX_POWER, GK6323_DMX_POWER_MASK,
				      pwr);
		histb_dmx_update_bits(dmx, GK6323_DMX_RAM_CLK_AUTO0, BIT(0), BIT(0));
		histb_dmx_update_bits(dmx, GK6323_DMX_RAM_CLK_AUTO1, BIT(15), BIT(15));
	}

	/* Do not inherit Fastboot interrupt ownership across the reset handoff. */
	histb_dmx_mask_all_interrupts(dmx);
	ret = readl_poll_timeout(dmx->regs + HISTB_FQ_INIT_DONE, status,
				 !(status & BIT(0)) &&
				 !(readl(dmx->regs + HISTB_OQ_INIT_DONE) & BIT(0)),
				 10, USEC_PER_SEC);
	if (ret)
		return ret;

	ret = histb_dmx_init_original(dmx);
	if (ret)
		return ret;

	if (dmx->soc->has_advca) {
		dmx->ca_info = readl(dmx->regs + HISTB_DMX_CA_INFO0);
		dmx->normal_csa2 = !(dmx->ca_info & (HISTB_DMX_CA_HARDONLY_CSA2 |
						     HISTB_DMX_CA_DISABLE_CSA2));
	}

	for (port = 0; port < HISTB_DMX_MAX_INPUTS; port++) {
		struct histb_dmx_input *input = &dmx->inputs[port];

		if (!input->clk)
			continue;
		histb_dmx_configure_port(input);
		histb_dmx_route_input(input, port + 1);
	}

	histb_dmx_reset_faults(dmx);
	return 0;
}

static int histb_dmx_restore_input_locked(struct histb_dmx_input *input)
{
	struct histb_dmx *dmx = input->dmx;
	unsigned int index;
	unsigned int id;
	int ret;

	for (index = 0; index < HISTB_DMX_CA_SLOTS; index++) {
		int slot = input->ca_slot_hw[index];

		if (slot < 0)
			continue;
		if (!dmx->normal_csa2)
			return -EOPNOTSUPP;
		ret = histb_dmx_clear_cw_locked(dmx, slot);
		if (ret)
			return ret;
		ret = histb_dmx_replay_cw_locked(dmx, input, index, slot);
		if (ret)
			return ret;
	}

	for (id = 0; id < HISTB_DMX_HW_CHANNELS; id++) {
		struct histb_dmx_channel *channel = &dmx->channels[id];

		if (channel->used && channel->input == input->port)
			histb_dmx_program_channel_locked(input, id, channel->pid);
	}

	input->record_enabled = false;
	input->selected_pid_mode = false;
	input->descrambled_record_mode = false;

	return 0;
}

static void histb_dmx_disable_interrupts(struct histb_dmx *dmx)
{
	histb_dmx_set_irq_live(dmx, false);
}

static void histb_dmx_shutdown(struct platform_device *pdev)
{
	struct histb_dmx *dmx = platform_get_drvdata(pdev);
	unsigned int port;
	int ret;

	mutex_lock(&dmx->ca_lock);
	WRITE_ONCE(dmx->hw_state, HISTB_DMX_HW_REMOVED);
	mutex_unlock(&dmx->ca_lock);
	cancel_delayed_work_sync(&dmx->partial_work);

	if (dmx->clocks_enabled)
		histb_dmx_disable_interrupts(dmx);
	synchronize_irq(dmx->irq);
	for (port = 0; port < HISTB_DMX_MAX_INPUTS; port++) {
		struct histb_dmx_input *input = &dmx->inputs[port];

		if (!input->dmx)
			continue;
		mutex_lock(&input->lock);
		mutex_lock(&dmx->ca_lock);
		if (dmx->clocks_enabled && input->running)
			histb_dmx_stop_stream(input);
		histb_dmx_report_queue_error(input);
		mutex_unlock(&dmx->ca_lock);
		mutex_unlock(&input->lock);
	}

	if (!dmx->clocks_enabled)
		return;
	ret = reset_control_assert(dmx->reset);
	if (ret)
		dev_err(dmx->dev, "failed to assert demux reset: %d\n", ret);
	histb_dmx_disable_clocks(dmx);
}

static int histb_dmx_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct histb_dmx *dmx;
	unsigned int port;
	int ret;

	dmx = kzalloc(sizeof(*dmx), GFP_KERNEL);
	if (!dmx)
		return -ENOMEM;

	kref_init(&dmx->ref);
	dmx->dev = get_device(dev);
	dmx->soc = device_get_match_data(dev);
	/* Registered first so every other devres cleanup precedes base put. */
	ret = devm_add_action_or_reset(dev, histb_dmx_put_context, dmx);
	if (ret)
		return ret;
	INIT_DELAYED_WORK(&dmx->partial_work, histb_dmx_partial_work);
	spin_lock_init(&dmx->reg_lock);
	mutex_init(&dmx->ca_lock);
	dmx->irq_pending = 0;
	dmx->active_oqs = 0;
	platform_set_drvdata(pdev, dmx);

	dmx->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dmx->regs))
		return PTR_ERR(dmx->regs);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "32-bit DMA is unavailable\n");

	dmx->core_clks[0].id = "bus";
	dmx->core_clks[1].id = "core";
	dmx->core_clks[2].id = "ref";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(dmx->core_clks),
				dmx->core_clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get core clocks\n");

	dmx->reset = devm_reset_control_get_exclusive(dev, "demux");
	if (IS_ERR(dmx->reset))
		return dev_err_probe(dev, PTR_ERR(dmx->reset),
				     "failed to get reset\n");

	ret = histb_dmx_parse_inputs(dmx);
	if (ret)
		return ret;

	ret = histb_dmx_enable_clocks(dmx);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable clocks\n");

	ret = histb_dmx_hw_initialize(dmx);
	if (ret) {
		dev_err(dev, "demux hardware initialization failed: %d\n", ret);
		goto assert_reset;
	}

	if (dmx->soc->has_advca)
		dev_info(dev, "CV200 CA: normal CSA2 clear-CW %s (CA_INFO0=%08x)\n",
			 dmx->normal_csa2 ? "available" : "unavailable", dmx->ca_info);

	dmx->irq = platform_get_irq(pdev, 0);
	if (dmx->irq < 0) {
		ret = dmx->irq;
		goto assert_reset;
	}

	ret = devm_request_threaded_irq(dev, dmx->irq, histb_dmx_irq,
					histb_dmx_irq_thread,
					IRQF_SHARED | IRQF_ONESHOT,
					dev_name(dev), dmx);
	if (ret) {
		ret = dev_err_probe(dev, ret, "failed to request IRQ\n");
		goto assert_reset;
	}

	WRITE_ONCE(dmx->hw_state, HISTB_DMX_HW_READY);
	histb_dmx_set_irq_live(dmx, true);

	for (port = 0; port < HISTB_DMX_MAX_INPUTS; port++) {
		if (!dmx->inputs[port].dmx)
			continue;

		ret = histb_dmx_register_input(&dmx->inputs[port]);
		if (ret) {
			dev_err(dev, "failed to register input %u: %d\n", port,
				ret);
			goto unregister_inputs;
		}
	}

	dev_info(dev,
		 "registered %u transport stream inputs (PID copy enabled, mode0=%08x)\n",
		 dmx->input_count, readl(dmx->regs + HISTB_DMX_MODE0));

	schedule_delayed_work(&dmx->partial_work,
			      msecs_to_jiffies(HISTB_PARTIAL_POLL_MS));
	return 0;

unregister_inputs:
	histb_dmx_shutdown(pdev);
	do {
		if (dmx->inputs[port].dmx)
			histb_dmx_unregister_input(&dmx->inputs[port]);
	} while (port--);
	return ret;

assert_reset:
	reset_control_assert(dmx->reset);
	histb_dmx_disable_clocks(dmx);

	return ret;
}

static int __maybe_unused histb_dmx_suspend(struct device *dev)
{
	struct histb_dmx *dmx = dev_get_drvdata(dev);
	unsigned int port;
	int ret = 0;

	cancel_delayed_work_sync(&dmx->partial_work);
	if (!dmx->clocks_enabled)
		return 0;
	histb_dmx_disable_interrupts(dmx);
	synchronize_irq(dmx->irq);

	for (port = 0; port < HISTB_DMX_MAX_INPUTS; port++) {
		struct histb_dmx_input *input = &dmx->inputs[port];

		if (!input->dmx)
			continue;
		mutex_lock(&input->lock);
		mutex_lock(&dmx->ca_lock);
		if (input->running)
			ret = histb_dmx_stop_stream(input);
		mutex_unlock(&dmx->ca_lock);
		mutex_unlock(&input->lock);
		if (ret)
			goto restore_streams;
	}

	ret = reset_control_assert(dmx->reset);
	if (ret)
		goto restore_streams;
	mutex_lock(&dmx->ca_lock);
	WRITE_ONCE(dmx->hw_state, HISTB_DMX_HW_OFF);
	mutex_unlock(&dmx->ca_lock);
	histb_dmx_disable_clocks(dmx);

	return 0;

restore_streams:
	histb_dmx_restart_streams(dmx);
	histb_dmx_set_irq_live(dmx, true);

	schedule_delayed_work(&dmx->partial_work,
			      msecs_to_jiffies(HISTB_PARTIAL_POLL_MS));
	return ret;
}

static int __maybe_unused histb_dmx_resume(struct device *dev)
{
	struct histb_dmx *dmx = dev_get_drvdata(dev);
	unsigned int port;
	int ret;

	ret = histb_dmx_enable_clocks(dmx);
	if (ret)
		goto resume_failed;

	ret = histb_dmx_hw_initialize(dmx);
	if (ret)
		goto resume_failed;

	for (port = 0; port < HISTB_DMX_MAX_INPUTS; port++) {
		struct histb_dmx_input *input = &dmx->inputs[port];

		if (!input->dmx)
			continue;
		mutex_lock(&input->lock);
		mutex_lock(&dmx->ca_lock);
		ret = histb_dmx_restore_input_locked(input);
		mutex_unlock(&dmx->ca_lock);
		mutex_unlock(&input->lock);
		if (ret)
			goto resume_failed;
	}

	mutex_lock(&dmx->ca_lock);
	WRITE_ONCE(dmx->hw_state, HISTB_DMX_HW_READY);
	mutex_unlock(&dmx->ca_lock);
	/* Start descriptor DMA only after every input's keys were restored. */
	histb_dmx_restart_streams(dmx);
	histb_dmx_set_irq_live(dmx, true);
	schedule_delayed_work(&dmx->partial_work,
			      msecs_to_jiffies(HISTB_PARTIAL_POLL_MS));
	return 0;

resume_failed:
	mutex_lock(&dmx->ca_lock);
	WRITE_ONCE(dmx->hw_state, HISTB_DMX_HW_FAULTED);
	mutex_unlock(&dmx->ca_lock);
	if (dmx->clocks_enabled) {
		histb_dmx_mask_all_interrupts(dmx);
		reset_control_assert(dmx->reset);
	}
	for (port = 0; port < HISTB_DMX_MAX_INPUTS; port++) {
		struct histb_dmx_input *input = &dmx->inputs[port];

		if (!input->dmx)
			continue;
		mutex_lock(&input->lock);
		mutex_lock(&dmx->ca_lock);
		histb_dmx_report_queue_error(input);
		input->running = false;
		input->record_enabled = false;
		mutex_unlock(&dmx->ca_lock);
		mutex_unlock(&input->lock);
	}
	histb_dmx_disable_clocks(dmx);
	/* A short DVB read can consume the ring error without returning it. */
	schedule_delayed_work(&dmx->partial_work,
			      msecs_to_jiffies(HISTB_PARTIAL_POLL_MS));
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(histb_dmx_pm_ops, histb_dmx_suspend,
				histb_dmx_resume);

static void histb_dmx_remove(struct platform_device *pdev)
{
	struct histb_dmx *dmx = platform_get_drvdata(pdev);
	unsigned int port;

	histb_dmx_shutdown(pdev);
	for (port = 0; port < HISTB_DMX_MAX_INPUTS; port++)
		if (dmx->inputs[port].dmx)
			histb_dmx_unregister_input(&dmx->inputs[port]);
}

static const struct histb_dmx_soc cv200_dmx = {
	.inputs = 6,
	.demuxes = 7,
	.has_advca = true,
};

static const struct histb_dmx_soc gk6323_dmx = {
	.inputs = 4,
	.demuxes = 5,
	.has_power_control = true,
	.has_ram_input = true,
	.oq_smmu_bypass_active_high = true,
};

static const struct of_device_id histb_dmx_of_match[] = {
	{ .compatible = "hisilicon,hi3798cv200-demux", .data = &cv200_dmx },
	{ .compatible = "goke,gk6323v100c-demux", .data = &gk6323_dmx },
	{ }
};
MODULE_DEVICE_TABLE(of, histb_dmx_of_match);

static struct platform_driver histb_dmx_driver = {
	.probe = histb_dmx_probe,
	.remove = histb_dmx_remove,
	.shutdown = histb_dmx_shutdown,
	.driver = {
		.name = "histb-dmx",
		.of_match_table = histb_dmx_of_match,
		.pm = pm_sleep_ptr(&histb_dmx_pm_ops),
	},
};
module_platform_driver(histb_dmx_driver);

MODULE_DESCRIPTION("HiSilicon HiSTB and Goke transport stream demultiplexer");
MODULE_LICENSE("GPL");
