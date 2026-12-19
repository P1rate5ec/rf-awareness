// Placeholder live view: connects to /ws, authenticates with the first message
// (the token is never put in the URL), and lists events and alerts as they arrive.
"use strict";
const MAX_ROWS = 200;

function addRow(listId, text) {
  const list = document.getElementById(listId);
  const li = document.createElement("li");
  li.textContent = text; // textContent only: never inject HTML
  list.prepend(li);
  while (list.children.length > MAX_ROWS) list.lastChild.remove();
}

function describeEvent(e) {
  const t = new Date(Math.floor(e.ts_ns / 1e6)).toISOString();
  return `${t} node ${e.node_id.slice(0, 8)} #${e.seq} ${e.kind} ${JSON.stringify(e.body)}`;
}

function connect(token) {
  const status = document.getElementById("status");
  const proto = location.protocol === "https:" ? "wss:" : "ws:";
  const ws = new WebSocket(`${proto}//${location.host}/ws`);
  ws.onopen = () => { ws.send(JSON.stringify({ token })); status.textContent = "authenticating"; };
  ws.onclose = () => { status.textContent = "disconnected"; };
  ws.onmessage = (m) => {
    const msg = JSON.parse(m.data);
    switch (msg.type) {
      case "hello": status.textContent = `connected as ${msg.name} (${msg.role})`; break;
      case "event": addRow("events", describeEvent(msg.event)); break;
      case "alert": addRow("alerts", `${msg.alert.severity} ${msg.alert.rule_id}: ${msg.alert.message}`); break;
      case "lagged": addRow("events", `(missed ${msg.missed} messages)`); break;
      case "error": status.textContent = `error: ${msg.error}`; break;
    }
  };
}

document.addEventListener("DOMContentLoaded", () => {
  document.getElementById("auth").addEventListener("submit", (ev) => {
    ev.preventDefault();
    connect(document.getElementById("token").value);
  });
});
