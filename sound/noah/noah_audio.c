/*
 * Noah audio driver for the noah-virt virtio-sound device (playback).
 *
 * A self-contained ALSA driver replacing the generic sound/virtio
 * glue on this product. The generic chain bootstraps transfers only
 * from device message completions and the OSS layer forwards writes
 * only on period boundaries, so short bursts (UI click ticks, ~2 KB)
 * sat in the OSS ring until the next write or close — audible seconds
 * late. This driver instead:
 *
 *   - uses a small (10 ms) hardware period, so a tick write crosses
 *     period boundaries inside its own write() call;
 *   - runs a 5 ms drain work while the stream is running that pushes
 *     pending ring data into the tx virtqueue. The hardware pointer
 *     advances on device completions only (no synthetic
 *     period_elapsed, so no xrun-style cutoffs of long streams), and
 *     the drain doubles as the bootstrap: data submitted after START
 *     is pushed within milliseconds instead of waiting for a chain
 *     kick that never comes.
 *
 * Playback only; capture and mixer are not provided (the vendor
 * stack degrades gracefully without them).
 *
 * Copyright (c) 2026 OpenNoah
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include <linux/delay.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/virtio.h>
#include <linux/virtio_config.h>
#include <linux/virtio_ids.h>
#include <linux/virtio_snd.h>
#include <linux/scatterlist.h>
#include <linux/workqueue.h>
#include <linux/completion.h>
#include <linux/slab.h>
#include <sound/core.h>
#include <sound/initval.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>

#define NOAH_NAME "noah-audio"
#define NOAH_TX_BUFS 16
#define NOAH_PERIOD_MS 10
/* isolation experiment: push a synthetic triangle tone instead of ring
 * data (bypasses the app/OSS write path entirely); remove when done */
#define NOAH_DRAIN_MS 5
/* largest period we may be asked for: 44.1 kHz, 10 ms, 2ch, S16 */
#define NOAH_PERIOD_MAX 1764
#define NOAH_TX_MEM (sizeof(struct virtio_snd_pcm_xfer) + NOAH_PERIOD_MAX + \
		     sizeof(struct virtio_snd_pcm_status))

struct noah_snd;

struct noah_txbuf {
	struct noah_snd *n;
	u8 *mem;
	struct scatterlist sg[2];
	struct scatterlist *sgl[2];
	struct virtio_snd_pcm_xfer *xfer;
	struct virtio_snd_pcm_status *status;
	u8 *payload;
	u32 payload_len;
	bool inflight;
};

struct noah_snd {
	struct virtio_device *vdev;
	struct snd_card *card;
	struct snd_pcm_substream *substream;
	struct virtqueue *ctlq;
	struct virtqueue *txq;

	spinlock_t lock;
	bool running;
	u32 played_off;		/* device-consumed ring offset (wrapped) */
	u32 sub_total;		/* bytes submitted, wrap-safe diff basis */
	u32 sub_off;		/* submitted ring offset (wrapped) */
	u32 buffer_bytes, period_bytes;
	unsigned int rate, channels, frame_bytes;
	u32 stream_id;
	bool dev_prepared;	/* device stream set up (RELEASE is legal) */
	bool dev_started;	/* device stream running (kept across sessions) */
	unsigned long last_done;	/* jiffies of the last tx completion */
	unsigned int dev_rate, dev_channels;
	u32 dev_buffer_bytes, dev_period_bytes;
	struct snd_pcm_hardware hw;

	struct delayed_work drain;
	struct noah_txbuf txbufs[NOAH_TX_BUFS];
};

/* the machine exposes exactly one noah sound device */
static struct noah_snd *noah_inst;

struct noah_ctlmsg {
	struct completion done;
	int rc;
	u8 *mem;
	size_t resp_off;
	bool async;	/* fire-and-forget: the completion frees it */
};

/* ALSA frame rate -> VIRTIO_SND_PCM_RATE_* (subset we allow) */
static const struct { unsigned int rate; int idx; } noah_rates[] = {
	{ 8000,  VIRTIO_SND_PCM_RATE_8000  },
	{ 11025, VIRTIO_SND_PCM_RATE_11025 },
	{ 16000, VIRTIO_SND_PCM_RATE_16000 },
	{ 22050, VIRTIO_SND_PCM_RATE_22050 },
	{ 32000, VIRTIO_SND_PCM_RATE_32000 },
	{ 44100, VIRTIO_SND_PCM_RATE_44100 },
	{ 48000, VIRTIO_SND_PCM_RATE_48000 },
};

static int noah_rate_idx(unsigned int rate)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(noah_rates); i++)
		if (noah_rates[i].rate == rate)
			return noah_rates[i].idx;
	return -1;
}

static void noah_ctl_complete(struct virtqueue *vq)
{
	unsigned int len;
	void *token;
	struct noah_ctlmsg *m;
	struct virtio_snd_hdr *hdr;

	while ((token = virtqueue_get_buf(vq, &len))) {
		m = token;
		if (m->async) {
			kfree(m->mem);
			kfree(m);
			continue;
		}
		hdr = (struct virtio_snd_hdr *)(m->mem + m->resp_off);
		m->rc = hdr->code == cpu_to_le32(VIRTIO_SND_S_OK) ? 0 : -EIO;
		complete(&m->done);
	}
}

static int noah_ctl(struct noah_snd *n, const void *req, size_t req_len,
		    size_t resp_len, int *rc_out)
{
	struct noah_ctlmsg *m;
	struct scatterlist sg[2];
	unsigned long flags;
	unsigned int notified;
	int rc;

	m = kzalloc(sizeof(*m), GFP_KERNEL);
	if (!m)
		return -ENOMEM;
	m->mem = kzalloc(req_len + resp_len, GFP_KERNEL);
	if (!m->mem) {
		kfree(m);
		return -ENOMEM;
	}
	memcpy(m->mem, req, req_len);
	m->resp_off = req_len;
	init_completion(&m->done);

	sg_init_table(sg, 2);
	sg_set_buf(&sg[0], m->mem, req_len);
	sg_set_buf(&sg[1], m->mem + req_len, resp_len);
	{
		struct scatterlist *sgl[2] = { &sg[0], &sg[1] };

		spin_lock_irqsave(&n->lock, flags);
		rc = virtqueue_add_sgs(n->ctlq, sgl, 1, 1, m, GFP_ATOMIC);
	}
	notified = rc == 0 && virtqueue_kick_prepare(n->ctlq);
	spin_unlock_irqrestore(&n->lock, flags);
	if (rc)
		goto err;
	if (notified)
		/*
		 * virtqueue_notify(), not virtqueue_kick(): the latter
		 * re-runs kick_prepare(), and prepare is one-shot (it
		 * clears num_added), so the re-check always says "no
		 * kick needed" and the notification is silently lost.
		 */
		virtqueue_notify(n->ctlq);

	if (!wait_for_completion_timeout(&m->done, msecs_to_jiffies(1000))) {
		rc = -ETIMEDOUT;
		goto err;
	}
	rc = m->rc;
err:
	kfree(m->mem);
	kfree(m);
	*rc_out = rc;
	return rc;
}

static void noah_tx_complete(struct virtqueue *vq)
{
	unsigned int len;
	void *token;
	struct noah_txbuf *tb;
	struct noah_snd *n;
	unsigned long flags;

	while ((token = virtqueue_get_buf(vq, &len))) {
		tb = token;
		n = tb->n;
		spin_lock_irqsave(&n->lock, flags);
		if (!tb->inflight) {
			/* stale completion from before a reconfiguration */
			spin_unlock_irqrestore(&n->lock, flags);
			continue;
		}
		tb->inflight = false;
		n->last_done = jiffies;
		n->played_off += tb->payload_len;
		if (n->played_off >= n->buffer_bytes)
			n->played_off -= n->buffer_bytes;
		spin_unlock_irqrestore(&n->lock, flags);
		snd_pcm_period_elapsed(n->substream);
		queue_delayed_work(system_power_efficient_wq, &n->drain, 0);
	}
}

/*
 * Drain the ALSA ring into the tx virtqueue while the stream runs.
 * Device-paced: the hardware pointer only advances on completions, so
 * we never run ahead of the device; the periodic re-queue is the
 * bootstrap that makes post-START writes play at write time.
 */
static void noah_drain_work(struct work_struct *work)
{
	struct delayed_work *dw = to_delayed_work(work);
	struct noah_snd *n = container_of(dw, struct noah_snd, drain);
	struct snd_pcm_runtime *runtime;
	unsigned long flags;
	u32 app_bytes, pending, off, chunk, inflight, sd;
	unsigned int i;
	bool notified = false;
	int rc;

	if (!n->running)
		return;
	runtime = n->substream->runtime;
	if (!runtime || !runtime->dma_area || !n->buffer_bytes)
		return;

	spin_lock_irqsave(&n->lock, flags);
	app_bytes = runtime->control->appl_ptr * n->frame_bytes;
	/*
	 * Classic wrapped-counter ring: the counters wrap, and the
	 * producer never fills the ring completely (one slot is left
	 * unfilled), so a full ring is never confused with an empty
	 * one. Pending is a plain wrap-safe unsigned diff; in-flight
	 * is the signed offset diff. Staging from the submitted
	 * position keeps inflight regions from being resent.
	 */
	sd = (s32)n->sub_off - (s32)n->played_off;
	if (sd < 0)
		sd += n->buffer_bytes;
	inflight = (u32)sd;
	pending = app_bytes - n->sub_total;
	if (pending > n->buffer_bytes - inflight - 1)
		pending = n->buffer_bytes - inflight - 1;
	if (!pending) {
		spin_unlock_irqrestore(&n->lock, flags);
		queue_delayed_work(system_power_efficient_wq, &n->drain,
				   msecs_to_jiffies(NOAH_DRAIN_MS));
		return;
	}
	off = n->sub_off;
	for (i = 0; i < NOAH_TX_BUFS && pending; i++) {
		struct noah_txbuf *tb = &n->txbufs[i];
		u8 *ring = runtime->dma_area;
		u32 first, c1;

		if (tb->inflight)
			continue;
		chunk = pending < n->period_bytes ? pending : n->period_bytes;
		if (chunk > NOAH_PERIOD_MAX)
			chunk = NOAH_PERIOD_MAX;
		first = n->buffer_bytes - off;
		c1 = first < chunk ? first : chunk;
		memcpy(tb->payload, ring + off, c1);
		if (chunk > c1)
			memcpy(tb->payload + c1, ring, chunk - c1);
		tb->payload_len = chunk;
		tb->sg[0].length =
			(unsigned int)((u8 *)tb->payload - tb->mem) + chunk;
		tb->inflight = true;
		/*
		 * No status sg on the tx message: this stack delivers
		 * the status descriptor to the device as a second OUT
		 * scatterlist, so its 8 bytes get appended to the audio
		 * the backend plays (a periodic noise burst every
		 * period). The driver never reads the status, and the
		 * device's status write into an empty in-sg list is a
		 * no-op.
		 */
		rc = virtqueue_add_sgs(n->txq, tb->sgl, 1, 0, tb, GFP_ATOMIC);
		if (rc) {
			tb->inflight = false;
			break;
		}
		notified |= virtqueue_kick_prepare(n->txq);
		n->sub_total += chunk;
		n->sub_off += chunk;
		if (n->sub_off >= n->buffer_bytes)
			n->sub_off -= n->buffer_bytes;
		pending -= chunk;
		off = (off + chunk) % n->buffer_bytes;
	}
	spin_unlock_irqrestore(&n->lock, flags);
	if (notified)
		virtqueue_notify(n->txq); /* see noah_ctl(): one-shot prepare */
	queue_delayed_work(system_power_efficient_wq, &n->drain,
			   msecs_to_jiffies(NOAH_DRAIN_MS));
}

static int noah_open(struct snd_pcm_substream *substream)
{
	struct noah_snd *n = noah_inst;

	if (!n)
		return -ENODEV;

	substream->runtime->hw = n->hw;
	snd_pcm_hw_constraint_integer(substream->runtime,
				      SNDRV_PCM_HW_PARAM_PERIODS);
	/*
	 * The vendor stack's first interactions (open-time SYNC,
	 * SETTRIGGER) assume a configured stream; an OPEN-state
	 * substream makes the core reject the sync drain and the
	 * first write. Mark the runtime as configured-not-started.
	 */
	substream->runtime->state = SNDRV_PCM_STATE_SETUP;
	return 0;
}

static snd_pcm_uframes_t noah_ptr_get(struct snd_pcm_substream *substream)
{
	struct noah_snd *n = noah_inst;

	if (!n)
		return -ENODEV;

	if (!n->buffer_bytes)
		return 0;
	return bytes_to_frames(substream->runtime,
			   n->played_off);
}

static void noah_dev_cmd(struct noah_snd *n, u32 code)
{
	struct virtio_snd_pcm_hdr p;
	int out;

	memset(&p, 0, sizeof(p));
	p.hdr.code = cpu_to_le32(code);
	p.stream_id = cpu_to_le32(n->stream_id);
	noah_ctl(n, &p, sizeof(p), sizeof(struct virtio_snd_hdr), &out);
}

/*
 * The device stream is kept running across sessions: stopping it while
 * audio is still queued between here and the host (device queue, mixing
 * engine, pipewire) left that audio held, and it played at the next
 * start - the tail of an MP3 in the following tick. With the device
 * running, whatever was submitted simply plays out and the host fills
 * any gap with silence.
 *
 * So a session end only waits for the submitted buffers to complete
 * (they play in real time, at most NOAH_TX_BUFS periods). If the device
 * stops consuming, fall back to stop + release, which hands every held
 * buffer back.
 */
static void noah_quiesce(struct noah_snd *n)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(1000);
	unsigned long flags;
	bool busy;
	int i;

	n->running = false;
	cancel_delayed_work_sync(&n->drain);
	for (;;) {
		busy = false;
		spin_lock_irqsave(&n->lock, flags);
		for (i = 0; i < NOAH_TX_BUFS; i++)
			busy |= n->txbufs[i].inflight;
		spin_unlock_irqrestore(&n->lock, flags);
		if (!busy || !time_before(jiffies, deadline))
			break;
		msleep(2);
	}
	if (busy && n->dev_prepared) {
		noah_dev_cmd(n, VIRTIO_SND_R_PCM_STOP);
		noah_dev_cmd(n, VIRTIO_SND_R_PCM_RELEASE);
		n->dev_started = false;
		n->dev_prepared = false;
	}
	spin_lock_irqsave(&n->lock, flags);
	for (i = 0; i < NOAH_TX_BUFS; i++)
		n->txbufs[i].inflight = false;
	n->played_off = 0;
	n->sub_total = 0;
	n->sub_off = 0;
	spin_unlock_irqrestore(&n->lock, flags);
}

static int noah_hw_params(struct snd_pcm_substream *substream,
			  struct snd_pcm_hw_params *params)
{
	struct noah_snd *n = noah_inst;

	if (!n)
		return -ENODEV;
	struct virtio_snd_pcm_set_params sp;
	int rc, idx, out, width;
	unsigned int rate, channels;
	u32 period_bytes, buffer_bytes;
	__u8 fmt;

	/*
	 * Always declare S16: this tree's OSS slave-format negotiation
	 * hands us an enum-as-mask (snd_mask_refine_set takes a raw
	 * mask), so params_format() here is not the ring's real format.
	 * The ring holds the client format verbatim (no conversion
	 * plugin on the direct path), and the vendor stack decodes its
	 * audio (mp3 jingles, 16-bit taps) to S16 - measured by
	 * comparing the app's write bytes against the ring head.
	 * Declaring anything else makes QEMU misconvert S16 samples and
	 * the playback is noise.
	 */
	fmt = VIRTIO_SND_PCM_FMT_S16;
	width = 2;
	rate = params_rate(params);
	idx = noah_rate_idx(rate);
	if (idx < 0)
		return -EINVAL;
	channels = params_channels(params);
	period_bytes = (rate * NOAH_PERIOD_MS / 1000) * width * channels;
	if (!period_bytes || period_bytes > NOAH_PERIOD_MAX)
		return -EINVAL;
	/*
	 * The ring is the core's DMA buffer: the core wraps appl_ptr and
	 * the dma_area writes at the negotiated buffer size, so the
	 * driver must stage against exactly that size.
	 */
	buffer_bytes = params_buffer_size(params) * width * channels;

	/* let what the previous session submitted play out first */
	noah_quiesce(n);

	n->channels = channels;
	n->frame_bytes = width * channels;
	n->rate = rate;
	n->period_bytes = period_bytes;
	n->buffer_bytes = buffer_bytes;

	rc = snd_pcm_lib_malloc_pages(substream, n->buffer_bytes);
	if (rc < 0)
		return rc;

	/* same device configuration: keep the running stream as is */
	if (n->dev_prepared && n->dev_rate == rate &&
	    n->dev_channels == channels &&
	    n->dev_buffer_bytes == buffer_bytes &&
	    n->dev_period_bytes == period_bytes)
		return 0;

	/*
	 * Format change. Do not STOP/RELEASE the device for it: the
	 * stop disables the host voice and pauses the pipewire stream,
	 * and the first short sound after the resume was lost (the
	 * first tick after closing the MP3 player never sounded).
	 * Instead re-set the params and re-prepare the running stream:
	 * QEMU re-inits only the guest-side voice (its host side keeps
	 * running at the fixed mixer format, playing silence), and the
	 * next START re-activates it. The re-init drops what the old
	 * voice still had mixed, so if the device took audio within the
	 * last 100 ms, give the host the rest of that time to play it.
	 * Only then: an unconditional wait made every open after an idle
	 * gap 100 ms slower, and the vendor wav player then dropped the
	 * wheel tick (it wrote its 130-byte lead-in and nothing else).
	 */
	if (n->dev_started) {
		unsigned long until = n->last_done + msecs_to_jiffies(100);

		if (time_before(jiffies, until))
			msleep(jiffies_to_msecs(until - jiffies));
		n->dev_started = false;	/* re-activate on next START */
	}

	memset(&sp, 0, sizeof(sp));
	sp.hdr.hdr.code = cpu_to_le32(VIRTIO_SND_R_PCM_SET_PARAMS);
	sp.hdr.stream_id = cpu_to_le32(n->stream_id);
	sp.buffer_bytes = cpu_to_le32(n->buffer_bytes);
	sp.period_bytes = cpu_to_le32(n->period_bytes);
	sp.channels = (__u8)n->channels;
	sp.format = fmt;
	sp.rate = (__u8)idx;
	rc = noah_ctl(n, &sp, sizeof(sp), sizeof(struct virtio_snd_hdr), &out);
	if (rc) {
		snd_pcm_lib_free_pages(substream);
		return rc;
	}
	n->dev_rate = rate;
	n->dev_channels = channels;
	n->dev_buffer_bytes = buffer_bytes;
	n->dev_period_bytes = period_bytes;
	if (n->dev_prepared) {
		/* apply the new params to the existing device stream */
		noah_dev_cmd(n, VIRTIO_SND_R_PCM_PREPARE);
	}
	return 0;
}

static int noah_hw_free(struct snd_pcm_substream *substream)
{
	if (noah_inst)
		noah_quiesce(noah_inst);
	return snd_pcm_lib_free_pages(substream);
}

static int noah_prepare(struct snd_pcm_substream *substream)
{
	struct noah_snd *n = noah_inst;
	struct virtio_snd_pcm_hdr p;
	int rc, out;

	if (!n)
		return -ENODEV;
	/*
	 * Counters restart at zero: after ops->prepare the core resets
	 * hw_ptr to 0 and sets appl_ptr = hw_ptr.
	 */
	noah_quiesce(n);
	if (n->dev_prepared)
		return 0;	/* device stream already set up (maybe running) */
	memset(&p, 0, sizeof(p));
	p.hdr.code = cpu_to_le32(VIRTIO_SND_R_PCM_PREPARE);
	p.stream_id = cpu_to_le32(n->stream_id);
	rc = noah_ctl(n, &p, sizeof(p), sizeof(struct virtio_snd_hdr), &out);
	if (!rc)
		n->dev_prepared = true;
	return rc;
}

static int noah_trigger(struct snd_pcm_substream *substream, int cmd)
{
	struct noah_snd *n = noah_inst;

	if (!n)
		return -ENODEV;
	struct virtio_snd_pcm_hdr p;
	int rc, out;

	memset(&p, 0, sizeof(p));
	p.stream_id = cpu_to_le32(n->stream_id);
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		if (!n->dev_started) {
			p.hdr.code = cpu_to_le32(VIRTIO_SND_R_PCM_START);
			rc = noah_ctl(n, &p, sizeof(p),
				      sizeof(struct virtio_snd_hdr), &out);
			if (rc)
				return rc;
			n->dev_started = true;
		}
		n->running = true;
		queue_delayed_work(system_power_efficient_wq, &n->drain,
				   msecs_to_jiffies(NOAH_DRAIN_MS));
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		/*
		 * May run in interrupt context, so no sleeping: just stop
		 * feeding (the drain work returns on !running). The device
		 * stream keeps running so what was submitted plays out
		 * instead of being held for the next start.
		 */
		n->running = false;
		cancel_delayed_work(&n->drain);
		return 0;
	default:
		return -EINVAL;
	}
}

static int noah_close(struct snd_pcm_substream *substream)
{
	struct noah_snd *n = noah_inst;
	struct snd_pcm_runtime *runtime;
	u64 ahead;

	/*
	 * The vendor stack closes the dsp right after writing a UI
	 * tick; the device's release flush drops unplayed buffers, so
	 * the tick would never sound. Play a short backlog out
	 * synchronously before letting the release happen; a long
	 * backlog (a stream being abandoned) is not worth blocking
	 * for and is dropped as before.
	 */
	if (!n || !n->running)
		return 0;
	runtime = n->substream->runtime;
	if (!runtime || !runtime->dma_area || !n->buffer_bytes)
		return 0;
	/*
	 * Gate on the monotonic submit counter, not the wrapped ring
	 * offset: played_off wraps every ringful, so the old diff
	 * counted each wrap as backlog and took the "long backlog,
	 * drop it" path for any session longer than the ring - the
	 * tick written right before close was never drained there.
	 */
	ahead = (u64)runtime->control->appl_ptr * n->frame_bytes -
		n->sub_total;
	if (ahead > 8 * 1764)
		return 0;
	if (ahead) {
		int spins = 0;
		u64 last_sub = ~0ULL;
		while (ahead > 0 && spins < 200) {
			u64 sub_ahead;
			noah_drain_work(&n->drain.work);
			sub_ahead = (u64)runtime->control->appl_ptr *
				n->frame_bytes - n->sub_total;
			/*
			 * Never spin forever: if a drain pass made no
			 * progress (buffers stuck inflight because the
			 * backend stopped consuming), give up and let
			 * the release drop the backlog as before.
			 */
			if (sub_ahead >= last_sub)
				break;
			last_sub = sub_ahead;
			spins++;
			ahead = sub_ahead;
		}
	}
	/*
	 * Everything submitted must have left the driver before the
	 * release stops the device: the device keeps queued tx buffers
	 * across a STOP (its START replays them), so a tail still in
	 * flight at close played at the start of the next session. Wait
	 * for the completions, bounded so a stuck device cannot hang
	 * the close.
	 */
	{
		unsigned long deadline = jiffies + msecs_to_jiffies(2000);

		while (time_before(jiffies, deadline)) {
			unsigned long flags;
			bool busy = false;
			int i;

			spin_lock_irqsave(&n->lock, flags);
			for (i = 0; i < NOAH_TX_BUFS; i++)
				busy |= n->txbufs[i].inflight;
			spin_unlock_irqrestore(&n->lock, flags);
			if (!busy)
				break;
			msleep(2);
		}
	}
	snd_pcm_kernel_ioctl(substream, SNDRV_PCM_IOCTL_DRAIN, NULL);
	return 0;
}

static const struct snd_pcm_ops noah_ops = {
	.close		= noah_close,
	.ioctl		= snd_pcm_lib_ioctl,
	.open		= noah_open,
	.hw_params	= noah_hw_params,
	.hw_free	= noah_hw_free,
	.prepare	= noah_prepare,
	.trigger	= noah_trigger,
	.pointer	= noah_ptr_get,
};

static int noah_probe(struct virtio_device *vdev)
{
	struct noah_snd *n;
	struct virtqueue *vqs[3];
	struct virtqueue_info info[3];
	int rc, i, streams = 0;

	n = kzalloc(sizeof(*n), GFP_KERNEL);
	if (!n)
		return -ENOMEM;
	n->vdev = vdev;
	n->stream_id = 0;
	spin_lock_init(&n->lock);
	INIT_DELAYED_WORK(&n->drain, noah_drain_work);
	noah_inst = n;

	virtio_cread(vdev, struct virtio_snd_config, streams, &streams);
	if (streams < 1) {
		rc = -ENODEV;
		goto err;
	}

	rc = snd_card_new(&vdev->dev, SNDRV_DEFAULT_IDX1,
			  SNDRV_DEFAULT_STR1, THIS_MODULE, 0, &n->card);
	if (rc < 0)
		goto err;
	n->card->private_data = n;

	{
		struct snd_pcm *pcm;

		rc = snd_pcm_new(n->card, NOAH_NAME, 0, 1, 0, &pcm);
		if (rc < 0)
			goto err_card;
		n->substream = &pcm->streams[SNDRV_PCM_STREAM_PLAYBACK].substream[0];
		n->substream->private_data = n;
		snd_pcm_set_ops(pcm, 0, &noah_ops);
		/* dynamic buffers: hw_params allocates via the core
		 * (same setup as sound/virtio) */
		snd_pcm_set_managed_buffer_all(pcm, SNDRV_DMA_TYPE_VMALLOC,
					       NULL, 0, 0);
	}

	/* constraints: S16_LE, 1-2 channels, 8-48 kHz */
	n->hw.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		     SNDRV_PCM_INFO_BATCH | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		     SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_PAUSE |
		     SNDRV_PCM_INFO_NO_REWINDS | SNDRV_PCM_INFO_SYNC_APPLPTR;
	n->hw.channels_min = 1;
	n->hw.channels_max = 2;
	/*
	 * S16_LE only: the vendor stack decodes its audio (mp3 jingles,
	 * 16-bit taps) to S16 and the OSS slave-format negotiation
	 * drifts to U8/S8 over a wider mask, desynchronising the
	 * declared device format from the samples actually in the ring
	 * (noise). With an exact mask the slave format always equals
	 * the client format; anything else converts via the OSS plugin.
	 */
	n->hw.formats = SNDRV_PCM_FMTBIT_S16_LE;
	/*
	 * Only the rates noah_rates[] can map to a device rate. With
	 * RATE_CONTINUOUS the core accepted any rate in range (the vendor
	 * wav player asks for 24000), then noah_hw_params() refused it
	 * with EINVAL, so the OSS SPEED ioctl failed and the click was
	 * never written. A discrete mask makes the core pick a supported
	 * rate and convert through the rate plugin.
	 */
	n->hw.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_11025 |
		      SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_22050 |
		      SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 |
		      SNDRV_PCM_RATE_48000;
	n->hw.rate_min = 8000;
	n->hw.rate_max = 48000;
	n->hw.buffer_bytes_max = 4 * 64 * 1024;
	n->hw.period_bytes_min = 64;
	n->hw.period_bytes_max = 64 * 1024;
	n->hw.periods_min = 2;
	n->hw.periods_max = 32;
	n->hw.fifo_size = 0;

	info[0] = (struct virtqueue_info){
		.name = "ctl", .callback = noah_ctl_complete
	};
	info[1] = (struct virtqueue_info){ .name = "event" };
	info[2] = (struct virtqueue_info){
		.name = "tx", .callback = noah_tx_complete
	};
	/* device order: ctrl, event, tx, rx (rx unused) */
	rc = virtio_find_vqs(vdev, 3, vqs, info, NULL);
	if (rc)
		goto err_card;
	n->ctlq = vqs[0];
	n->txq = vqs[2];

	for (i = 0; i < NOAH_TX_BUFS; i++) {
		struct noah_txbuf *tb = &n->txbufs[i];

		tb->n = n;
		tb->mem = kmalloc(NOAH_TX_MEM, GFP_KERNEL);
		if (!tb->mem) {
			rc = -ENOMEM;
			goto err_vqs;
		}
		tb->xfer = (struct virtio_snd_pcm_xfer *)tb->mem;
		tb->payload = tb->mem + sizeof(*tb->xfer);
		tb->status = (struct virtio_snd_pcm_status *)
			(tb->mem + sizeof(*tb->xfer) + NOAH_PERIOD_MAX);
		sg_init_table(tb->sg, 2);
		sg_set_buf(&tb->sg[0], tb->mem,
			   sizeof(*tb->xfer) + NOAH_PERIOD_MAX);
		sg_set_buf(&tb->sg[1], tb->status, sizeof(*tb->status));
		tb->sgl[0] = &tb->sg[0];
		tb->sgl[1] = &tb->sg[1];
	}

	rc = snd_card_register(n->card);
	if (rc)
		goto err_vqs;
	vdev->priv = n;
	return 0;

err_vqs:
	virtio_reset_device(vdev);
err_card:
	snd_card_free(n->card);
err:
	kfree(n);
	return rc;
}

static void noah_remove(struct virtio_device *vdev)
{
	struct noah_snd *n = vdev->priv;
	int i;

	if (!n)
		return;
	cancel_delayed_work_sync(&n->drain);
	n->running = false;
	noah_inst = NULL;
	snd_card_free(n->card);
	for (i = 0; i < NOAH_TX_BUFS; i++)
		kfree(n->txbufs[i].mem);
	kfree(n);
}

static const struct virtio_device_id noah_ids[] = {
	{ VIRTIO_ID_SOUND, VIRTIO_DEV_ANY_ID },
	{ 0 },
};

static struct virtio_driver noah_audio_driver = {
	.driver.name		= KBUILD_MODNAME,
	.driver.owner		= THIS_MODULE,
	.id_table		= noah_ids,
	.probe			= noah_probe,
	.remove			= noah_remove,
};

module_virtio_driver(noah_audio_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Noah virtio-sound audio (playback)");