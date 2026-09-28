# Feasibility Evidence Guidelines

## 1. Define the task

Before starting a new feasibility study, establish the objective and proposed conclusions, the
authoritative truth or reference implementation, sampling rates, units and coordinate frames,
allowed error sources, phase transition mechanism, scenario matrix, and automatic and manual
acceptance criteria. Do not ask for information already present in task materials. Ask only when a
missing fact would materially change the approach. The current project's scenario matrix is an
example, not a mandatory template for future tasks.

Give each task one versioned configuration and one authoritative execution entry point. Run
artifacts must retain a configuration snapshot, source or algorithm hashes, input/output mapping,
the global time axis, phase transition evidence, failure logs, and automatic integrity results.
Do not omit or overwrite failed scenarios. Existing run directories remain read-only.

## 2. Four distinct conclusions

Evidence and reports must state these conclusions separately, without inferring one from another:

1. **Truth correctness:** The generator matches authoritative reference formulas, with correct
   units, coordinate frames, time axis, and boundary continuity.
2. **Interface contract completeness:** No samples are lost or duplicated; increments and rates
   are converted exactly once; phase transitions and field mappings are correct.
3. **Algorithm health:** Initialization counts, returned phases, fault codes, and internal
   compensation values are reasonable and traceable.
4. **Engineering accuracy:** AVP or task metrics meet explicitly defined thresholds, durations,
   and statistical methods.

Passing the first three layers does not automatically establish engineering accuracy. Interface
verification also does not replace truth certification.

## 3. Recommended sequence

First certify formulas against an independent reference. Then run a minimal zero-error closed loop
and a reference baseline. After the zero-error loop passes, introduce noise, bias, scale factors,
mounting error, delay, flexure, and complex motion one at a time as needed. Avoid introducing
several inseparable variables simultaneously. Record each phase's first and last sample, input
updates, commands and responses, and final state.

When residuals appear, isolate generator, interface, and algorithm effects in that order. If
navigation and truth use different Earth, gravity, coning, or sculling compensation models, list
both sets of formulas and constants and accumulate theoretical differences over the actual run
duration. Preserve alignment-estimated biases as read-only evidence and compare them with later
error slopes. Never modify ideal IMU data, secretly add bias, reset state, or feed back truth merely
to match the output.

## 4. Acceptance and delivery

Automatic checks must cover, at minimum, configuration and matrix completeness, file inventory,
hashes, sample counts, time monotonicity, field mapping, phase sequence, fault codes, and failure
evidence. Mark manual review items as pending, passed, or failed; never default them to passed.
The final report must list conclusions for each layer, limits, unresolved issues, and reproducible
commands. A versioned study has complete evidence only after its required verification commands
pass. Complete evidence still does not imply acceptable engineering accuracy.
