<script lang="ts">
  import { onMount } from "svelte";
  import type { PanelClient } from "#tg/panel";
  import contract from "../contract.json";
  import { reportReader, videoStatus, type Report } from "./monitor.ts";

  let { client }: { client: PanelClient } = $props();
  let config = $state<Record<string, string>>({});
  let saving = $state(true);
  let error = $state("");
  async function refreshSettings() {
    try {
      config = await client.getConfig();
      error = "";
    } catch {
      error = "Could not read analog settings.";
    } finally {
      saving = false;
    }
  }
  onMount(() => { void refreshSettings(); });

  async function change(key: string, value: string) {
    saving = true;
    try {
      await client.setConfig({ [key]: value });
      await refreshSettings();
    } catch {
      saving = false;
      error = "Could not save the setting. Reload settings and try again.";
    }
  }

  let visible = $state(false);
  let visibilityState = $state<DocumentVisibilityState>();
  let video = $state<ReturnType<typeof videoStatus> | null>(null);
  let report = $state<Report | null>(null);
  let failed = $state(false);
  let connected = $state(false);

  function observe(node: HTMLElement) {
    const observer = new IntersectionObserver(([entry]) => { visible = entry.isIntersecting; });
    observer.observe(node);
    return { destroy: () => observer.disconnect() };
  }

  $effect(() => {
    if (!visible || visibilityState !== "visible") return;
    let stopped = false;
    let timer: ReturnType<typeof setTimeout>;
    let reader = reportReader();
    let channel = "";
    const refresh = async () => {
      try {
        const running = (await client.status()).running;
        if (stopped) return;
        connected = running;
        const text = running ? new TextDecoder().decode(await client.readFile(contract.panel.status)) : "";
        const next = videoStatus(text);
        if (stopped) return;
        if (!next.live || next.channel !== channel) {
          reader = reportReader();
          report = null;
        }
        channel = next.channel;
        video = next;
        failed = false;
        if (next.live) {
          report = reader(text, performance.now());
        }
      } catch {
        if (stopped) return;
        failed = true;
        connected = false;
        video = null;
        report = null;
        reader = reportReader();
      }
      if (!stopped) timer = setTimeout(refresh, 3000);
    };
    void refresh();
    return () => { stopped = true; clearTimeout(timer); video = null; report = null; };
  });
</script>

<svelte:document bind:visibilityState />

<section use:observe aria-label="Analog video">
  <div class="row between">
    <strong>Video</strong>
    <span class="pill" class:ok={connected && video?.live} class:idle={!connected || !video?.live}>
      {#if failed}Status unavailable{:else if !connected}Offline{:else if video}
        {video.label}{video.channel ? ` · ${video.channel}` : ""}
      {:else}Checking…{/if}
    </span>
  </div>
  {#if connected && video?.live}
    <dl>
      <div><dt>Signal</dt><dd>{video.signal != null ? `${video.signal} dB` : "—"}</dd></div>
      <div><dt>Sync</dt><dd>{video.sync != null ? `${video.sync}%` : "—"}</dd></div>
      <div title="Estimated mean delay from a line of video to the panel"><dt>Panel delay</dt><dd>{report?.delay != null ? `≈ ${report.delay.toFixed(2)} ms` : "—"}</dd></div>
      <div title="100% is one CPU core"><dt>Viewer CPU</dt><dd>{report?.cpu != null ? `${report.cpu.toFixed(0)}%` : "—"}</dd></div>
    </dl>
    {#if report?.issues.length}
      <p class="small" role="status">Last 10 s · {report.issues.join(" · ")}</p>
    {/if}
  {/if}
</section>

{#if error}
  <p role="alert">{error} <button disabled={saving} onclick={refreshSettings}>Reload settings</button></p>
{/if}
{#each Object.entries(client.manifest.config ?? {}) as [key, field] (key)}
  {@const current = config[key] ?? (field.type === "bool" ? (field.default ? "1" : "0") : String(field.default))}
  <label>
    <span>{field.label}{#if field.help}<small>{field.help}</small>{/if}</span>
    {#if field.type === "bool"}
      <input type="checkbox" disabled={saving || !!error} checked={current === "1"}
        onchange={(e) => change(key, e.currentTarget.checked ? "1" : "0")} />
    {:else}
      <select disabled={saving || !!error} value={current} onchange={(e) => change(key, e.currentTarget.value)}>
        {#each field.options ?? [] as option}
          <option value={option}>{option}</option>
        {/each}
      </select>
    {/if}
  </label>
{/each}

<style>
  .between, label { display: flex; justify-content: space-between; align-items: center; gap: 12px; }
  label { padding-block: 12px; border-bottom: 1px solid var(--line, #8885); }
  select { max-width: 42%; }
  small { display: block; opacity: 0.75; margin-top: 4px; }
  .ok { color: var(--ok, #20864c); }
  .idle { opacity: 0.75; }
  section { container-type: inline-size; border: 1px solid var(--line, #8885); border-radius: var(--r-sm); padding: 12px 16px; }
  dl { display: grid; grid-template-columns: repeat(4, 1fr); gap: 10px; margin: 12px 0 0; }
  @container (max-width: 450px) { dl { grid-template-columns: repeat(2, 1fr); } }
  dt { color: var(--muted); font-size: 13px; }
  dd { margin: 0; font-size: 18px; font-weight: 650; font-variant-numeric: tabular-nums; }
  p { color: var(--warn); margin: 8px 0 0; }
</style>
