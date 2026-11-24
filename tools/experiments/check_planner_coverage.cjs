// Recalculate coverage using the original June planner engine.
const assert = require("node:assert/strict");
const crypto = require("node:crypto");
const fs = require("node:fs");
const path = require("node:path");

const engineFile = process.argv[2];
if (!engineFile) {
  throw new Error("Usage: node tools/experiments/check_planner_coverage.cjs <archived engine.js>");
}

const data = require("../../docs/testing/data/june-planner-coverage.json");
const enginePath = path.resolve(engineFile);
const hash = crypto.createHash("sha256").update(fs.readFileSync(enginePath)).digest("hex");
assert.equal(hash, data.engine_sha256, "Use the engine from the exact recorded revision");
const engine = require(enginePath);

const obstacleSettings = { ...data.settings, raceMode: "obstacle" };
const candidates = engine.allCandidates();
assert.equal(candidates.length, data.obstacle_candidate_layouts);
const legalVariants = candidates.reduce((count, layout) =>
  count + engine.legalRunVariants(layout, obstacleSettings).length, 0);
assert.equal(legalVariants, data.obstacle_candidate_variants);

for (const [raceMode, expected] of Object.entries(data.coverage)) {
  const settings = { ...data.settings, raceMode };
  const records = data.records.filter(record => record.raceMode === raceMode);
  const passes = records.filter(record => record.result === "pass");
  for (const record of records) {
    const layout = engine.parseConfigKey(record.layoutKey);
    const legal = engine.legalRunVariants(layout, settings).map(engine.runVariantKey);
    assert(legal.includes(record.variantKey), `Invalid variant for ${record.layoutKey}`);
    assert(["pass", "issue"].includes(record.result));
  }
  const attempts = engine.coverageFromRecords(records, settings);
  const passOnly = engine.coverageFromRecords(passes, settings);
  const targetOnly = set => [...set].filter(key => attempts.targets.has(key)).sort();
  assert.deepEqual({
    targets: [...attempts.targets].sort(),
    attempted_targets: targetOnly(attempts.covered),
    pass_targets: targetOnly(passOnly.covered),
    issue_targets: targetOnly(attempts.failed),
    layouts: attempts.attemptedLayouts.size,
    variants: attempts.attemptedVariantKeys.size,
  }, expected);

  console.log(`${raceMode}: ${records.length} records, ${passes.length} passes, ` +
              `${expected.layouts} layouts, ${expected.variants} layout/run variants, ` +
              `${expected.pass_targets.length}/${expected.targets.length} classes with a pass, ` +
              `${expected.issue_targets.length} classes associated with issues`);
}
