// Gazebo ENU coordinates in metres. Spatial scoring uses a spherical body envelope.
const radius = 0.40;
const boxes = [
  {name: "north_rack", center: [5, 1.4, 1.5], size: [4, 1.6, 3]},
  {name: "south_rack", center: [5, -1.4, 1.5], size: [4, 1.6, 3]},
  {name: "north_wall", center: [5, 5.5, 2], size: [14, 0.2, 4]},
  {name: "south_wall", center: [5, -3, 2], size: [14, 0.2, 4]},
  {name: "west_wall", center: [-2, 1.25, 2], size: [0.2, 8.7, 4]},
  {name: "east_wall", center: [12, 1.25, 2], size: [0.2, 8.7, 4]}
];

function route(name) {
  const start = [0, 0, 1.5], goal = [10, 0, 1.5];
  if (!["short", "wide"].includes(name)) throw Error("Choose short or wide");
  const outbound = name === "short" ? [start, goal] :
    [start, [0, 3.8, 1.5], [10, 3.8, 1.5], goal];
  return [...outbound, ...outbound.slice(0, -1).reverse()];
}

function clearance(point) {
  if (point.length !== 3 || !point.every(Number.isFinite)) throw Error("Invalid ENU position");
  let nearest = {obstacle: "ground", metres: point[2] - radius};
  for (const {name, center, size} of boxes) {
    const q = point.map((x, i) => Math.abs(x - center[i]) - size[i] / 2);
    const signed = Math.hypot(...q.map(x => Math.max(0, x))) + Math.min(0, Math.max(...q));
    if (signed - radius < nearest.metres) nearest = {obstacle: name, metres: signed - radius};
  }
  return nearest;
}

// For each linear segment, clearance is 1-Lipschitz in position. A closest sample
// is at most half a step away, giving a conservative interval for the true minimum.
function score(points, step = 0.02) {
  if (points.length < 2 || !Number.isFinite(step) || step <= 0) throw Error("Invalid trajectory");
  let best = {metres: Infinity}, length = 0;
  for (let i = 1; i < points.length; i++) {
    const a = points[i-1], b = points[i];
    clearance(a); clearance(b);
    const delta = b.map((x, axis) => x - a[axis]);
    const distance = Math.hypot(...delta), n = Math.max(1, Math.ceil(distance / step));
    length += distance;
    for (let j = 0; j <= n; j++) {
      const p = a.map((v, axis) => v + delta[axis] * j / n);
      const value = clearance(p);
      if (value.metres < best.metres) best = {...value, position_enu: p};
    }
  }
  return {length_m: length, minimum_upper_m: best.metres, minimum_lower_m: best.metres - step/2,
    nearest: best.obstacle, position_enu: best.position_enu};
}

function world(template) {
  if (!/<world\s+name=["']default["']/.test(template) || !template.includes("</world>"))
    throw Error("Expected PX4 default.sdf");
  const models = boxes.map(({name, center, size}) => {
    const shape = "<geometry><box><size>" + size.join(" ") + "</size></box></geometry>";
    return '<model name="' + name + '"><static>true</static><pose>' + center.join(" ") +
      ' 0 0 0</pose><link name="body"><collision name="box">' + shape +
      '</collision><visual name="box">' + shape + '</visual></link></model>';
  });
  return template.replace(/(<world\s+name=)["']default["']/, '$1"warehouse"')
    .replace("</world>", models.join("\n") + "\n</world>");
}

module.exports = {boxes, route, clearance, score, world};
