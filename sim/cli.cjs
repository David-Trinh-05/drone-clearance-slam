const fs = require("node:fs");
const {route, score, world} = require("./warehouse.cjs");
const [command, value] = process.argv.slice(2);
switch (command) {
  case "world":
    process.stdout.write(world(fs.readFileSync(value, "utf8"))); break;
  case "reference":
    console.log(JSON.stringify(score(route(value)), null, 2)); break;
  case "waypoints":
    console.log(JSON.stringify(route(value))); break;
  case "score":
    console.log(JSON.stringify(score(JSON.parse(fs.readFileSync(value, "utf8"))), null, 2)); break;
  default: throw Error("Use world DEFAULT_SDF | reference short|wide | waypoints short|wide | score ENU_JSON");
}
