<script>
  import { onMount } from "svelte";

  let url = $state("");
  let socket;
  let telem = $state({});
  let config = $state({});
  let displayedSensors = $state([]);
  let polling = $state(false);
  function connectToSocket() {
    socket = new WebSocket(`ws://${url}:7200/data/forward?source=umbilical`);

    // 2. Listen for connection open
    socket.addEventListener("open", (event) => {
      console.log("Connected to WebSocket server");
    });

    // 3. Listen for incoming messages
    socket.addEventListener("message", (event) => {
      telem = JSON.parse(event.data);
    });

    // 4. Handle connection close
    socket.addEventListener("close", (event) => {
      console.log(
        `Disconnected (Code: ${event.code}, Reason: ${event.reason})`,
      );
    });

    // 5. Handle errors
    socket.addEventListener("error", (error) => {
      console.error("WebSocket error:", error);
    });
  }

  async function fetchConfig() {
    const activeResponse = await fetch(
      `http://${url}:7200/operator/active-configuration`,
    );
    let fetchedConfig = await activeResponse.json();
    const configsResponse = await fetch(`http://${url}:7200/operator/mappings`);
    let mappings = await configsResponse.json();
    console.log(fetchedConfig);
    console.log(mappings);
    console.log(mappings[fetchedConfig.configuration_id]);
    config = mappings[fetchedConfig.configuration_id];
  }

  function addSensor(sensor) {
    if (!displayedSensors.includes(sensor)) {
      displayedSensors.push(sensor);
    }
  }

  async function poll() {
    if (polling) {
      fetchConfig();
    }
  }

  async function clickValve(name, state) {
    console.log("CLICKING");
    const res = await fetch(`http://${url}:7200/operator/command`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        command: "click_valve",
        target: name,
        state: state,
      }),
    });
    if (!res.ok) console.error(res.status, await res.text());
  }

  onMount(() => {
    setInterval(poll, 1000);
  });
</script>

<div class="text-white bg-gray-800 h-screen">
  <h1 class="text-2xl text-blue-500">Websocket tester</h1>
  <label for="url">URL: </label>
  <input
    type="text"
    placeholder="enter url"
    id="url"
    bind:value={url}
    class="border"
  />
  <button onclick={() => connectToSocket()}>Submit</button>
  <button onclick={() => socket?.close()}>Close Socket</button>
  <button onclick={fetchConfig}>Fetch config</button>
  <label for="autorefresh">Toggle polling</label>
  <input
    type="checkbox"
    name="autorefresh"
    id="autorefresh"
    bind:checked={polling}
  />

  <div class="">
    <h2>Telemetry</h2>
    <div class="w-full m-4">
      {#each Object.entries(telem?.valve_states || {}).sort() as [valveName, state]}
        <div class="flex gap-2">
          <div class="p-4 bg-black text-white flex-1">{valveName}</div>
          <div
            class={[
              "flex-1",
              {
                "bg-red-400": state.commanded === "closed",
                "bg-green-400": state.commanded === "open",
              },
            ]}
          >
            {state.commanded}
          </div>
          <div
            class={[
              "flex-1",
              {
                "bg-red-400": state.actual === "closed",
                "bg-green-400": state.actual === "open",
                "bg-blue-400": state.actual === "fault",
                "bg-gray-400": state.actual === "disconnected",
                "bg-gray-800 text-white": state.actual === "undetermined",
              },
            ]}
          >
            {state.actual}
          </div>
          <div class="flex-1 bg-green-400">
            <button onclick={() => clickValve(valveName, "open")}>Open</button>
          </div>
          <div class="flex-1 bg-red-400">
            <button onclick={() => clickValve(valveName, "close")}>
              Close
            </button>
          </div>
        </div>
      {/each}
    </div>
    <div>
      <h2>Config:</h2>
      {#each config as sensor}
        {#if sensor.sensor_type === "pt"}
          <div>{sensor.board_id} {sensor.text_id}</div>
        {/if}
      {/each}
    </div>
    <div>
      <select onchange={(e) => addSensor(e.currentTarget.value)}>
        <option value="" disabled selected>Select a sensor</option>
        {#each config as sensor}
          <option value={sensor.text_id}>{sensor.text_id}</option>
        {/each}
      </select>
    </div>
    <div>
      {#each displayedSensors as sensor}
        <div>
          {sensor}
          {telem.sensor_readings[sensor].value}
          {telem.sensor_readings[sensor].unit}
        </div>
      {/each}
    </div>
  </div>
</div>
