// Exercise the production extension synchronously in a web-like environment.
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const { zstdCompressSync } = require("node:zlib");
const env = { module: {}, window: {}, console, TextDecoder, TextEncoder, URL, atob };
vm.runInNewContext(fs.readFileSync("dist/extension.js", "utf8"), env);
const converters = [];
env.module.exports.activate({ registerMessageConverter: (c) => converters.push(c) });
const first = converters.find((c) => c.fromSchemaName === "cloudini_bundle/msg/Bundle").converter;
const slot = converters.find((c) => c.outputTopic === "/cloudini/views/ground");
const raw = Buffer.from([0, 0, 128, 63, 0, 0, 0, 0, 0, 0, 0, 0]);
const layout = {
  header: { frame_id: "sensor", stamp: { sec: 12, nsec: 123 } },
  width: 1,
  height: 1,
  point_step: 12,
  row_step: 12,
  data: new Uint8Array(),
  is_dense: true,
  is_bigendian: false,
  fields: ["x", "y", "z"].map((name, i) => ({ name, datatype: 7, offset: 4 * i, count: 1 })),
};
const base = { topic: "/a", layout, mode: 1, payload: zstdCompressSync(raw) };
const delta = {
  topic: "/b",
  layout,
  mode: 2,
  payload: Buffer.concat([Buffer.from([0, 0, 0, 0, 1]), zstdCompressSync(Buffer.from([1]))]),
};
const message = { version: 2, entries: [base, delta] };
assert.deepEqual(Buffer.from(first(message).data), raw);
assert.equal(slot.create({})({ message }), undefined);
const select = slot.create({ cloudini_ground: "/b" });
assert.deepEqual(Buffer.from(select({ message }).data), raw);
const legacy = {
  ...delta,
  payload: zstdCompressSync(Buffer.concat([Buffer.from([1, 0, 0, 0]), Buffer.alloc(12)])),
};
assert.deepEqual(
  Buffer.from(select({ message: { version: 1, entries: [base, legacy] } }).data),
  raw,
);
assert.equal(select({ message: { version: 2, entries: [base] } }), undefined);
assert.throws(() => first({ version: 2, entries: [base, { ...delta, payload: raw }] }));
assert.throws(() => first({ version: 7, entries: [base] }));
assert.deepEqual(Buffer.from(first({ ...message }).data), raw);
for (const version of [3, 4, 5, 6]) {
  const cells = Buffer.alloc(version === 6 ? 9 : 12);
  const trailer = Buffer.alloc(version === 3 ? 8 : 32);
  trailer.writeDoubleLE(0.125, trailer.length - 8);
  if (version === 3) {
    cells.writeFloatLE(8);
  } else {
    trailer.writeDoubleLE(2);
    cells.writeIntLE(-8, 0, version === 6 ? 3 : 4);
  }
  const entries = [
    { ...base, payload: Buffer.concat([zstdCompressSync(cells), trailer]) },
    { ...delta, payload: Buffer.concat([delta.payload, trailer]) },
  ];
  assert.deepEqual(Buffer.from(select({ message: { version, entries } }).data), raw);
}
const root = process.argv[2];
let count = 0;
if (root)
  for (const dir of fs.readdirSync(root)) {
    const path = root + "/" + dir + "/";
    const bundle = JSON.parse(fs.readFileSync(path + "bundle.json", "utf8"));
    bundle.entries.forEach((e, i) => {
      e.payload = fs.readFileSync(path + "p" + i);
    });
    bundle.entries.forEach((e, i) => {
      const output = slot.create({ cloudini_ground: e.topic })({ message: bundle });
      assert.equal(output.header, e.layout.header);
      assert.equal(output.fields, e.layout.fields);
      const bytes = Buffer.from(output.data),
        expected = fs.readFileSync(path + i);
      assert(
        bytes.equals(expected),
        dir + " " + e.topic + " mismatch at " + bytes.findIndex((b, j) => b !== expected[j]),
      );
      ++count;
    });
  }
console.log("Converter checks passed. Additional reference clouds:", count);
