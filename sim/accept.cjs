// Check inspection legs against the intended corridors and ordered waypoints.
const fs = require("node:fs");
const assert = require("node:assert/strict");
const {route, score} = require("./warehouse.cjs");

const [name, traceFile] = process.argv.slice(2);
const points = JSON.parse(fs.readFileSync(traceFile, "utf8"));
const targets = route(name);
const report = score(points);
const distance = (a, b) => Math.hypot(...a.map((value, i) => value - b[i]));
const tolerance = 0.08;
let index = 0;
assert.ok(distance(points[0], targets[0]) < tolerance, "start outside tolerance");
for (const point of points) {
  if (index < targets.length && distance(point, targets[index]) < tolerance) index++;
}
assert.equal(index, targets.length, "missed a waypoint");
assert.ok(distance(points.at(-1), targets.at(-1)) < tolerance, "return outside tolerance");
const margin = process.argv[4] === undefined ? 0 : Number(process.argv[4]);
assert.ok(Number.isFinite(margin) && margin >= 0, "invalid clearance margin");
assert.ok(report.minimum_lower_m > margin, "insufficient clearance");
const crossings = points.filter(([x]) => x >= 3 && x <= 7);
assert.ok(crossings.length, "no rack crossing");
for (const [, y, z] of crossings) {
  assert.ok(z + 0.4 <= 3, "flight over rack height");
  if (name === "short") assert.ok(Math.abs(y) < 0.6, "outside short aisle");
  else assert.ok(y > 2.2 && y < 5.4, "outside wide aisle");
}
console.log(JSON.stringify({samples: points.length, waypoints_reached: index, ...report}, null, 2));
