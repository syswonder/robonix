// Exercise the actual panel logic without ROS, a browser or a timer loop.
const fs = require("fs"), vm = require("vm"), assert = require("assert");
const src = fs.readFileSync(require("path").join(__dirname, "../src/mapping_rbnx/webui_static/app.js"), "utf8");
const section = (start, end) => src.slice(src.indexOf(start), src.indexOf(end, src.indexOf(start)));
const elements = {}, pending = [];
const session = {supported: true, session_id: "a"};
const ctx = {
  MI: {generation: 1, mapping_session: session},
  URLSearchParams, setTimeout, clearTimeout, AbortController,
  document: {getElementById: id => elements[id] ??= {value: "current", children: [], replaceChildren() {}}},
  paneOpen: () => true,
  fetch: url => new Promise(resolve => pending.push({url, resolve})),
};
vm.runInNewContext(
  section("let CHECKPOINT_REQUEST", "// Bootstrap") +
  section("function checkpointKey", "async function mappingPost") +
  section("async function loadCheckpoints", "async function loadLib"), ctx);
const poll = () => ctx.renderCheckpointState(session);
async function reply(generation, scope = "current") {
  assert.equal(pending.length, 1);
  const {url, resolve} = pending.shift();
  assert(url.endsWith("scope=" + scope));
  resolve({json: async () => ({ok: true, scope, context: {generation}, checkpoints: []})});
  await new Promise(resolve => setImmediate(resolve));
}
(async () => {
  poll();
  await reply(0); // First response predates the current state.
  poll();
  await reply(1);
  assert.equal(elements["checkpoint-list"].textContent, "No checkpoints in this scope.");
  session.state = "saving";
  poll();
  assert.equal(pending.length, 0);
  Object.assign(session, {review_pending: true, review_token: "event", review_blocker: "Odometry stale"});
  poll();
  assert(elements["confirm-live-map"].disabled);
  assert(elements["checkpoint-policy"].textContent.includes("Odometry stale"));
  session.review_blocker = "";
  poll();
  assert(!elements["confirm-live-map"].disabled);
  session.review_pending = false;
  poll();
  assert(elements["confirm-live-map"].hidden);
  session.last_checkpoint = {checkpoint_id: "1", created_at: 10};
  poll();
  for (let i = 0; i < 20; i++) poll();
  await reply(1);
  assert.equal(pending.length, 0);
  ctx.loadCheckpoints();
  ctx.MI.generation = 2;
  poll();
  elements["checkpoint-scope"].value = "all";
  ctx.loadCheckpoints();
  await reply(1);
  await reply(2, "all");
  poll();
  assert.equal(pending.length, 0);
  assert(elements["checkpoint-context"].textContent.includes("All historical"));
  console.log("PASS: stale first response, completed save, slow list, scope and generation changes");
})().catch(e => {console.error(e); process.exit(1);});
