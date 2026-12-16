//! Read registered qualification evidence and bind reviewer decisions to its content hashes.
use super::{
    experiment_replay::{files, read},
    observation,
};
use anyhow::{bail, ensure, Context, Result};
use dorobot_nexus_native::{sha256_bytes, sha256_file};
use serde_json::{json, Value};
use std::{
    fs,
    io::Write,
    path::Path,
    process::{Command, Stdio},
    time::{SystemTime, UNIX_EPOCH},
};

const NAMESPACE: &str = "aisle-studio-simulation-qualification-v1";

pub struct Request<'a> {
    pub op: &'a str,
    pub state: &'a Path,
    pub robot: &'a str,
    pub id: Option<&'a str>,
    pub expected: &'a str,
    pub case: usize,
    pub exposure: usize,
    pub retry: Option<&'a (String, String)>,
    pub controller: Option<&'a Path>,
    pub reviewer: &'a str,
    pub rationale: &'a str,
}

use dorobot_nexus_native::evidence_json::canonical;
fn digest(v: &Value) -> String {
    sha256_bytes(canonical(v).as_bytes())
}
fn save(path: &Path, value: &Value) -> Result<()> {
    let mut tmp = tempfile::NamedTempFile::new_in(path.parent().context("Missing review folder")?)?;
    tmp.write_all(canonical(value).as_bytes())?;
    tmp.as_file().sync_all()?;
    tmp.persist(path)?;
    Ok(())
}
fn check_file(path: &Path, expected: &Value) -> Result<()> {
    ensure!(
        expected.as_str() == Some(&sha256_file(path)?),
        "Evidence changed: {}",
        path.display()
    );
    Ok(())
}
fn ssh(args: &[&str], decision: &Value) -> Result<String> {
    let mut child = Command::new("ssh-keygen")
        .args(args)
        .env("SSH_ASKPASS_REQUIRE", "never")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()?;
    child
        .stdin
        .take()
        .context("Missing signing input")?
        .write_all(canonical(decision).as_bytes())?;
    let out = child.wait_with_output()?;
    ensure!(
        out.status.success(),
        "Qualification signature failed: {}",
        String::from_utf8_lossy(&out.stderr).trim()
    );
    Ok(String::from_utf8(out.stdout)?)
}
fn principal(s: &str) -> Result<&str> {
    ensure!(
        s.len() <= 128
            && s.as_bytes().first().is_some_and(u8::is_ascii_alphanumeric)
            && s.bytes()
                .all(|b| b.is_ascii_alphanumeric() || b".@_+-".contains(&b)),
        "Invalid reviewer identity"
    );
    Ok(s)
}
fn authenticate(entry: &Value) -> Result<()> {
    let trust = std::env::var("DOROBOT_QUALIFICATION_ALLOWED_SIGNERS")
        .context("Configure trusted qualification signers")?;
    let mut sig = tempfile::NamedTempFile::new()?;
    sig.write_all(
        entry["signature"]
            .as_str()
            .context("Missing signature")?
            .as_bytes(),
    )?;
    sig.flush()?;
    let d = &entry["decision"];
    ssh(
        &[
            "-Y",
            "verify",
            "-n",
            NAMESPACE,
            "-f",
            &trust,
            "-I",
            principal(d["reviewer"].as_str().unwrap_or(""))?,
            "-s",
            sig.path().to_str().context("Signature path")?,
        ],
        d,
    )?;
    Ok(())
}
fn history(dir: &Path, id: &str, verdict: &str) -> Result<Vec<Value>> {
    let path = dir.join("reviews.json");
    if !path.exists() {
        return Ok(vec![]);
    }
    let entries: Vec<Value> = serde_json::from_slice(&fs::read(path)?)?;
    let mut previous = Value::Null;
    for (i, entry) in entries.iter().enumerate() {
        authenticate(entry)?;
        let d = &entry["decision"];
        ensure!(
            d["registration_sha256"] == id
                && d["verdict_sha256"] == verdict
                && d["previous"] == previous
                && d["sequence"] == i + 1,
            "Broken review history"
        );
        previous = json!(digest(entry));
    }
    Ok(entries)
}

fn exposures(case: &Path, row: &Value) -> Result<Vec<std::path::PathBuf>> {
    let paths = files(&case.join("release-observations"))?
        .into_iter()
        .filter(|p| matches!(p.extension().and_then(|e| e.to_str()), Some("npz" | "png")))
        .collect::<Vec<_>>();
    let mut hashes = json!({});
    for p in &paths {
        hashes[p
            .file_name()
            .and_then(|v| v.to_str())
            .context("Invalid exposure name")?] = json!(sha256_file(p)?);
    }
    ensure!(
        row["artifacts"]["release_packets_sha256"] == digest(&hashes)
            && row["artifacts"]["release_exposures"] == paths.len(),
        "Release exposures differ from verified case"
    );
    Ok(paths)
}
fn check_case(case: &Path, row: &Value, reg: &Value) -> Result<()> {
    if row["verified"] != true {
        return Ok(());
    }
    check_file(&case.join("controller.json"), &reg["controller_sha256"])?;
    let receipt = read(&case.join("spec-receipt.json"))?;
    let result = read(&case.join("result.json"))?;
    check_file(
        &case.join("spec-receipt.json"),
        &row["spec"]["receipt_sha256"],
    )?;
    check_file(
        &case.join("spec-measurement.json"),
        &row["spec"]["measurement_sha256"],
    )?;
    ensure!(
        receipt["request_id"] == row["spec"]["request_id"]
            && receipt["run_id"] == row["spec"]["run_id"]
            && receipt["backend"] == "Nexus"
            && receipt["controller_sha256"] == reg["controller_sha256"]
            && receipt["package"] == reg["spec_skill"]["package"]
            && receipt["observation_inputs"] == reg["observation_inputs"]
            && receipt["measured_result_sha256"] == row["spec"]["measurement_sha256"]
            && result["task_success"] == row["passed"],
        "Trial receipt changed"
    );
    let measurement = read(&case.join("spec-measurement.json"))?;
    let mut facts = result.clone();
    let fields = facts.as_object_mut().context("Invalid trial measurement")?;
    for key in ["spec_skill", "spec_request_id", "spec_receipt_sha256"] {
        fields.remove(key);
    }
    let pin = &reg["spec_skill"];
    ensure!(
        result["spec_skill"] == *pin
            && result["spec_request_id"] == receipt["request_id"]
            && result["spec_receipt_sha256"] == row["spec"]["receipt_sha256"]
            && receipt["task_success"] == facts["task_success"]
            && facts == measurement
            && receipt["runtime"] == pin["runtime"]
            && receipt["verb"] == pin["package"]["verb"]
            && receipt["package_sha256"] == pin["package"]["package_sha256"],
        "SPEC measurement differs from the trial result"
    );
    if reg["robot"] == "Nano" {
        for (file, key) in [
            ("result.json", "result_sha256"),
            ("calibration.json", "calibration_sha256"),
            ("actions.jsonl", "actions_sha256"),
            ("source.json", "source_sha256"),
            ("motor-targets.f64", "motor_sha256"),
        ] {
            check_file(&case.join(file), &row[key])?;
        }
        exposures(case, row)?;
    } else {
        let artifacts = row["artifacts"]
            .as_object()
            .context("Missing G1 artifact receipts")?;
        for name in [
            "impact.json",
            "impact-contacts.json",
            "wrist-trace.npz",
            "motor-work.npz",
            "result.json",
        ] {
            ensure!(artifacts.contains_key(name), "Missing {name} receipt");
        }
        for (name, hash) in artifacts {
            ensure!(
                Path::new(name).file_name().and_then(|n| n.to_str()) == Some(name),
                "Invalid artifact name"
            );
            check_file(&case.join(name), hash)?;
        }
    }
    Ok(())
}
fn case_description(req: &Request, row: &Value, rows: &[Value], suite: &Value) -> (String, String) {
    if row["verified"] != true {
        return (
            format!(
                "Case {} · unverified\n{}",
                req.case,
                row["issue"].as_str().unwrap_or("Evidence incomplete")
            ),
            String::new(),
        );
    }
    let verdict = if row["passed"] == true {
        "passed"
    } else {
        "failed"
    };
    let label = if req.retry.is_some() {
        "Disclosed retry"
    } else {
        "Case"
    };
    let mut lines = vec![format!(
        "{label} {} · {verdict} · {} guard bypasses",
        req.case,
        row["guard_bypasses"].as_u64().unwrap_or(0)
    )];
    let passes = |slice: &[Value]| {
        slice
            .iter()
            .filter(|r| r["verified"] == true && r["passed"] == true)
            .count()
    };
    let coverage;
    if req.robot == "G1" {
        let boundary = (suite["boundary_cases"].as_u64().unwrap_or(0) as usize).min(rows.len());
        let (corners, interior) = rows.split_at(boundary);
        coverage = format!(
            "{}/{} boundary impacts passed · {}/{} interior impacts passed",
            passes(corners),
            corners.len(),
            passes(interior),
            interior.len()
        );
        let recipe = &row["opening"]["recipe"];
        let recovered = row["recovery_s"]
            .as_f64()
            .map(|s| format!("{s:.2} s recovery"))
            .unwrap_or_else(|| "no stable recovery".to_owned());
        lines.push(format!(
            "{} kg at {} m/s · lateral offset {} m",
            recipe["mass_kg"], recipe["speed_m_s"], recipe["lateral_m"]
        ));
        lines.push(format!(
            "{} two-foot-supported steps · {} mm settled wrist error · {recovered}",
            row["loaded_steps"], row["wrist_error_mm"]
        ));
        if let Some(reasons) = row["reasons"].as_array() {
            lines.extend(reasons.iter().filter_map(Value::as_str).map(str::to_owned));
        }
    } else {
        coverage = if req.retry.is_some() {
            "Development run · disclosed retry".into()
        } else if rows.iter().all(|r| r["verified"] == true) {
            let n = rows.len() as f64;
            let fraction = passes(rows) as f64 / n;
            let z = 1.959963984540054;
            let denominator = 1. + z * z / n;
            let center = (fraction + z * z / (2. * n)) / denominator;
            let radius =
                z * (fraction * (1. - fraction) / n + z * z / (4. * n * n)).sqrt() / denominator;
            format!(
                "Layout success · 95% Wilson interval {:.1}%–{:.1}%",
                100. * (center - radius).max(0.),
                100. * (center + radius).min(1.)
            )
        } else {
            String::new()
        };
        lines.push(format!(
            "Layout seed {} · {} scored ticks",
            row["opening"]["seed"], row["physics_ticks"]
        ));
        if let Some(colors) = suite["color_order"].as_array() {
            for color in colors.iter().filter_map(Value::as_str) {
                let cube = &row["cubes"][color];
                let result = if cube["passed"] == true {
                    "passed"
                } else {
                    "failed"
                };
                lines.push(format!(
                    "{color} {result} · {} airborne grip ticks · {} final tabletop contact ticks",
                    cube["opposing_finger_airborne_ticks"], cube["table_contact_tail_ticks"]
                ));
            }
        }
        if let Some(error) = row["error"].as_str() {
            lines.push(error.to_owned())
        }
    }
    (lines.join("\n"), coverage)
}

fn inspect(
    req: &Request,
    dir: &Path,
    rows: &[Value],
    reg: &Value,
    suite: &Value,
) -> Result<(Value, Vec<u8>)> {
    let mut row = rows
        .get(req.case)
        .context("Choose a recorded case")?
        .clone();
    let mut case = dir.join(format!("case-{:03}", req.case));
    if let Some((trial, receipt)) = req.retry {
        ensure!(
            reg["robot"] == "Nano"
                && trial.split_once('-').is_some_and(|(a, b)| [a, b]
                    .iter()
                    .all(|s| !s.is_empty() && s.bytes().all(|c| c.is_ascii_digit()))),
            "Invalid retry"
        );
        case = req
            .state
            .parent()
            .context("Missing qualification state")?
            .join("case-replays")
            .join(dir.file_name().unwrap())
            .join(case.file_name().unwrap())
            .join(trial);
        let cmp = read(&case.join("comparison.json"))?;
        ensure!(
            cmp["trial"] == trial.as_str()
                && cmp["case"] == req.case
                && cmp["original_registration"].as_str() == req.id
                && cmp["baseline_receipt_sha256"] == row["spec"]["receipt_sha256"]
                && cmp["candidate_receipt"]["receipt_sha256"] == receipt.as_str()
                && cmp["baseline_receipt_sha256"] != receipt.as_str(),
            "Retry differs from selected case"
        );
        check_file(
            &case.join("controller.json"),
            &cmp["candidate_controller_sha256"],
        )?;
        let opening = row["opening"].clone();
        row = cmp["evidence"].clone();
        row["spec"] = cmp["candidate_receipt"].clone();
        row["opening"] = opening;
        ensure!(
            row["passed"] == cmp["candidate_passed"],
            "Retry verdict changed"
        );
        check_file(
            &case.join("spec-receipt.json"),
            &row["spec"]["receipt_sha256"],
        )?;
        check_file(&case.join("result.json"), &row["result_sha256"])?;
    } else {
        check_case(&case, &row, reg)?;
    }
    let (summary, coverage) = case_description(req, &row, rows, suite);
    let mut view = json!({"index":req.case,"exposures":0,"exposure_index":req.exposure,"coverage":coverage,"summary":summary});
    if reg["robot"] != "Nano" || row["verified"] != true {
        return Ok((view, vec![]));
    }
    check_file(&case.join("calibration.json"), &row["calibration_sha256"])?;
    check_file(&case.join("actions.jsonl"), &row["actions_sha256"])?;
    let paths = exposures(&case, &row)?;
    view["exposures"] = json!(paths.len());
    if paths.is_empty() {
        return Ok((view, vec![]));
    }
    let path = paths
        .get(req.exposure)
        .context("Choose a recorded exposure")?;
    let tick: u64 = path
        .file_stem()
        .and_then(|v| v.to_str())
        .context("Missing exposure tick")?
        .parse()?;
    let actions = observation::journal(&case.join("actions.jsonl"))?;
    let action = actions
        .iter()
        .find(|a| a["op"] == "release observation" && a["tick"] == tick)
        .context("Missing release action")?;
    ensure!(
        action["stamp_ns"].as_u64() == tick.checked_mul(10_000_000),
        "Release exposure time differs from its physics tick"
    );
    let image = if path.extension().is_some_and(|ext| ext == "png") {
        image::open(path)?.into_rgb8()
    } else {
        observation::packet(
            path,
            &read(&case.join("calibration.json"))?,
            action["stamp_ns"]
                .as_u64()
                .context("Missing exposure time")?,
        )?
        .image
    };
    view["width"] = json!(image.width());
    view["height"] = json!(image.height());
    view["caption"] = json!(format!(
        "{} release · tick {tick}",
        action["color"].as_str().unwrap_or("Cube")
    ));
    view["frame_sha256"] = json!(sha256_bytes(image.as_raw()));
    Ok((view, image.into_raw()))
}

pub fn review(req: Request) -> Result<(Value, Vec<u8>)> {
    fs::create_dir_all(req.state)?;
    let mut ids = Vec::new();
    for p in files(req.state)? {
        let Some(id) = p.file_name().and_then(|n| n.to_str()) else {
            continue;
        };
        if id.len() != 64
            || !id.bytes().all(|b| b.is_ascii_hexdigit())
            || !p.join("registration.json").is_file()
        {
            continue;
        }
        let reg = read(&p.join("registration.json"))?;
        if reg["robot"] == req.robot && digest(&reg) == id {
            ids.push((p.metadata()?.modified()?, id.to_owned()));
        }
    }
    ids.sort_by(|a, b| b.cmp(a));
    let ids: Vec<_> = ids.into_iter().map(|(_, id)| id).collect();
    let selected = req.id.or_else(|| ids.first().map(String::as_str));
    let mut view = json!({"ids":ids,"selected":selected,"robot":req.robot});
    let Some(id) = selected else {
        ensure!(req.op == "list", "Select a qualification");
        return Ok((view, vec![]));
    };
    ensure!(ids.iter().any(|s| s == id), "Selected registration changed");
    view["id"] = json!(id);
    let dir = req.state.join(id);
    let _lock = if matches!(req.op, "approve" | "reject" | "handoff") {
        let f = fs::OpenOptions::new()
            .create(true)
            .truncate(false)
            .write(true)
            .open(dir.join("operation.lock"))?;
        f.try_lock()?;
        Some(f)
    } else {
        None
    };
    let reg = read(&dir.join("registration.json"))?;
    ensure!(digest(&reg) == id, "Registration changed");
    check_file(&dir.join("suite.json"), &reg["manifest_sha256"])?;
    let suite = read(&dir.join("suite.json"))?;
    let children = files(&dir)?;
    let count = |prefix: &str, suffix: &str| {
        children
            .iter()
            .filter(|p| {
                p.file_name()
                    .and_then(|n| n.to_str())
                    .is_some_and(|s| s.starts_with(prefix) && s.ends_with(suffix))
            })
            .count()
    };
    for key in ["cases", "required", "protocol", "controller_sha256"] {
        view[key] = reg[key].clone();
    }
    view["started"] = json!(count("case-", ".log"));
    view["finished"] = json!(count("attempt-", ".json"));
    view["package"] = reg["spec_skill"]["package"].clone();
    view["sensors"] = reg["observation_inputs"].clone();
    if !dir.join("verification.json").is_file() {
        ensure!(req.op == "list", "Verify this qualification first");
        return Ok((view, vec![]));
    }
    let report = read(&dir.join("verification.json"))?;
    let rows = read(&dir.join("qualification-rows.json"))?;
    ensure!(
        report["rows_sha256"] == digest(&rows)
            && report["registration_sha256"] == id
            && report["controller_sha256"] == reg["controller_sha256"]
            && report["robot"] == reg["robot"],
        "Verification differs from registered evidence"
    );
    let rows = rows.as_array().context("Invalid qualification rows")?;
    ensure!(
        report["cases"] == rows.len()
            && reg["cases"] == rows.len()
            && rows.iter().enumerate().all(|(i, r)| r["index"] == i),
        "Invalid case index"
    );
    let verdict = digest(&report);
    if req.op != "list" {
        ensure!(req.expected == verdict, "Evidence changed since selection")
    }
    if req.op == "inspect" {
        return inspect(&req, &dir, rows, &reg, &suite);
    }
    let mut history = history(&dir, id, &verdict)?;
    if req.op != "list" {
        ensure!(req.id.is_some(), "Select the qualification to review");
        check_file(&dir.join("controller.json"), &reg["controller_sha256"])?;
        let verified = rows.iter().filter(|r| r["verified"] == true).count();
        let passed = rows.iter().filter(|r| r["passed"] == true).count();
        let bypasses: u64 = rows
            .iter()
            .map(|r| r["guard_bypasses"].as_u64().unwrap_or(0))
            .sum();
        let required = reg["required"]
            .as_u64()
            .context("Missing success requirement")?;
        ensure!(
            required > 0
                && report["required"] == required
                && report["verified"] == verified
                && report["successes"] == passed
                && report["guard_bypasses"] == bypasses
                && report["qualified"]
                    == (verified == rows.len() && passed as u64 >= required && bypasses == 0),
            "Qualification measurements and verdict differ"
        );
        let mut requests = std::collections::HashSet::new();
        let mut runs = std::collections::HashSet::new();
        for (i, row) in rows.iter().enumerate() {
            ensure!(
                suite["commitments"][i] == digest(&row["opening"]),
                "Qualification case opening changed"
            );
            ensure!(
                dir.join(format!("case-{i:03}.log")).is_file(),
                "Missing case log"
            );
            if row["verified"] == true {
                let request = row["spec"]["request_id"]
                    .as_str()
                    .context("Missing SPEC request")?;
                let run = row["spec"]["run_id"].as_str().context("Missing SPEC run")?;
                ensure!(
                    !request.is_empty()
                        && !run.is_empty()
                        && requests.insert(request)
                        && runs.insert(run),
                    "Reused or empty SPEC identity"
                );
                ensure!(
                    read(&dir.join(format!("attempt-{i:03}.json")))?["exit_code"] == 0,
                    "Trial did not exit successfully"
                );
            }
            check_case(&dir.join(format!("case-{i:03}")), row, &reg)?;
        }
        match req.op {
            "approve" | "reject" => {
                ensure!(
                    req.op == "reject" || report["qualified"] == true,
                    "Approval requires a qualified verdict"
                );
                let reason = req.rationale.trim();
                ensure!(
                    (1..=2000).contains(&reason.chars().count()),
                    "Enter a review rationale"
                );
                let now = arrow_array::temporal_conversions::timestamp_us_to_datetime(
                    SystemTime::now()
                        .duration_since(UNIX_EPOCH)?
                        .as_micros()
                        .try_into()?,
                )
                .context("Invalid system clock")?
                .and_utc()
                .to_rfc3339();
                let decision = json!({"scope":"Nexus simulation","registration_sha256":id,"verdict_sha256":verdict,"reviewer":principal(req.reviewer)?,"disposition":req.op,"rationale":reason,"sequence":history.len()+1,"previous":history.last().map(digest),"at":now});
                let key = std::env::var("DOROBOT_QUALIFICATION_SIGNING_KEY")
                    .context("Configure the qualification signing key")?;
                let signature = ssh(&["-Y", "sign", "-n", NAMESPACE, "-f", &key, "-"], &decision)?;
                let entry = json!({"decision":decision,"signature":signature});
                authenticate(&entry)?;
                history.push(entry);
                save(&dir.join("reviews.json"), &json!(history))?;
            }
            "handoff" => {
                ensure!(
                    report["qualified"] == true
                        && history
                            .last()
                            .is_some_and(|e| e["decision"]["disposition"] == "approve"),
                    "Handoff requires current trusted approval"
                );
                check_file(
                    req.controller.context("Select the reviewed controller")?,
                    &reg["controller_sha256"],
                )?;
                let dossier = json!({"scope":"Nexus simulation","registration":reg,"verification":report,"decisions":history,"physical_qualification":false});
                let name = format!("handoff-{}.json", digest(&dossier));
                save(&dir.join(&name), &dossier)?;
                view["exported"] = json!(name);
            }
            _ => bail!("Unknown qualification operation"),
        }
    }
    view["failures"]=json!(rows.iter().filter(|r|r["passed"]!=true).map(|r|json!({"index":r["index"],"reason":r["issue"].as_str().or(r["error"].as_str()).unwrap_or("Transfer or support criteria failed")})).collect::<Vec<_>>());
    view["report"] = report;
    view["verdict_sha256"] = json!(verdict);
    view["latest_review"] = history
        .last()
        .map(|e| e["decision"].clone())
        .unwrap_or_default();
    Ok((view, vec![]))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn legacy_signature_bytes_preserve_unicode_and_exponents() {
        assert_eq!(
            canonical(&json!({"é":"🧊","a":[1e-6,1.0]})),
            r#"{"a":[1e-06,1.0],"\u00e9":"\ud83e\uddca"}"#
        );
    }
    #[cfg(unix)]
    #[test]
    fn trusted_decisions_and_handoff_are_bound_to_unmodified_evidence() {
        // Run the signing operation in a child to keep its ephemeral keys out of other tests.
        const TEST:&str="api::qualification::tests::trusted_decisions_and_handoff_are_bound_to_unmodified_evidence";
        if std::env::var_os("AISLE_TEST_REVIEW_SIGNER").is_none() {
            let work = tempfile::tempdir().unwrap();
            let key = work.path().join("reviewer");
            assert!(Command::new("ssh-keygen")
                .args(["-q", "-t", "ed25519", "-N", "", "-f"])
                .arg(&key)
                .status()
                .unwrap()
                .success());
            let trust = work.path().join("allowed");
            fs::write(
                &trust,
                format!(
                    "reviewer {}",
                    fs::read_to_string(key.with_extension("pub")).unwrap()
                ),
            )
            .unwrap();
            assert!(Command::new(std::env::current_exe().unwrap())
                .args(["--exact", TEST])
                .env("AISLE_TEST_REVIEW_SIGNER", "1")
                .env("DOROBOT_QUALIFICATION_ALLOWED_SIGNERS", trust)
                .env("DOROBOT_QUALIFICATION_SIGNING_KEY", key)
                .status()
                .unwrap()
                .success());
            return;
        }
        let state = tempfile::tempdir().unwrap();
        let stage = tempfile::tempdir_in(state.path()).unwrap();
        let p = stage.path();
        let controller = json!({"robot":"Nano","kind":"table-transfer"});
        save(&p.join("controller.json"), &controller).unwrap();
        let source_hash = sha256_file(&p.join("controller.json")).unwrap();
        let opening = json!({"seed":81});
        let suite = json!({"controller_sha256":source_hash,"cases":1,"commitments":[digest(&opening)],"color_order":["red"]});
        save(&p.join("suite.json"), &suite).unwrap();
        let reg = json!({"robot":"Nano","protocol":"fixture","cases":1,"required":1,"controller_sha256":source_hash,"manifest_sha256":digest(&suite),"spec_skill":{"package":{"package_sha256":"fixture"}},"observation_inputs":["onboard_rgb"]});
        let id = digest(&reg);
        save(&p.join("registration.json"), &reg).unwrap();
        let case = p.join("case-000");
        fs::create_dir(&case).unwrap();
        let measurement = json!({"task_success":true});
        let receipt = json!({"task_success":true,"package_sha256":"fixture","controller_sha256":source_hash,"backend":"Nexus","package":reg["spec_skill"]["package"],"observation_inputs":reg["observation_inputs"],"request_id":"request1","run_id":"run1","measured_result_sha256":digest(&measurement)});
        let result = json!({"task_success":true,"spec_skill":reg["spec_skill"],"spec_request_id":"request1","spec_receipt_sha256":digest(&receipt)});
        let mut rows = json!([{"index":0,"opening":opening,"verified":true,"passed":true,"guard_bypasses":0,"spec":{"receipt_sha256":digest(&receipt),"measurement_sha256":digest(&measurement),"request_id":"request1","run_id":"run1"}}]);
        for (name, value) in [
            ("controller.json", &controller),
            ("result.json", &result),
            ("spec-measurement.json", &measurement),
            ("spec-receipt.json", &receipt),
            ("source.json", &json!({})),
            ("calibration.json", &json!({"joint_names":["j"]})),
        ] {
            save(&case.join(name), value).unwrap();
        }
        let frame_dir = case.join("release-observations");
        fs::create_dir(&frame_dir).unwrap();
        image::RgbImage::from_pixel(6, 2, image::Rgb([255, 0, 0]))
            .save(frame_dir.join("000001.png"))
            .unwrap();
        fs::write(case.join("actions.jsonl"),b"{\"op\":\"release observation\",\"tick\":1,\"stamp_ns\":10000000,\"color\":\"red\"}\n").unwrap();
        fs::write(case.join("motor-targets.f64"), [0; 8]).unwrap();
        fs::write(p.join("case-000.log"), "").unwrap();
        save(&p.join("attempt-000.json"), &json!({"exit_code":0})).unwrap();
        for (name, key) in [
            ("result.json", "result_sha256"),
            ("source.json", "source_sha256"),
            ("calibration.json", "calibration_sha256"),
            ("actions.jsonl", "actions_sha256"),
            ("motor-targets.f64", "motor_sha256"),
        ] {
            rows[0][key] = json!(sha256_file(&case.join(name)).unwrap());
        }
        rows[0]["artifacts"] = json!({"release_packets_sha256":digest(&json!({"000001.png":sha256_file(&frame_dir.join("000001.png")).unwrap()})),"release_exposures":1});
        let report = json!({"cases":1,"verified":1,"successes":1,"required":1,"guard_bypasses":0,"qualified":true,"rows_sha256":digest(&rows),"registration_sha256":id,"controller_sha256":source_hash,"robot":"Nano","failed_cases":[]});
        save(&p.join("qualification-rows.json"), &rows).unwrap();
        save(&p.join("verification.json"), &report).unwrap();
        let dir = state.path().join(&id);
        fs::rename(p, &dir).unwrap();
        let expected = digest(&report);
        let ctrl = dir.join("controller.json");
        let request = |op| Request {
            op,
            state: state.path(),
            id: Some(&id),
            expected: &expected,
            case: 0,
            exposure: 0,
            retry: None,
            controller: Some(&ctrl),
            reviewer: "reviewer",
            rationale: "Reviewed simulated case",
            robot: "Nano",
        };
        assert_eq!(review(request("inspect")).unwrap().1.len(), 36);
        assert!(review(request("handoff")).is_err());
        assert_eq!(
            review(request("approve")).unwrap().0["latest_review"]["sequence"],
            1
        );
        let dossier = review(request("handoff")).unwrap().0["exported"]
            .as_str()
            .unwrap()
            .to_owned();
        assert_eq!(
            read(&dir.join(dossier)).unwrap()["physical_qualification"],
            false
        );
        assert_eq!(
            review(request("reject")).unwrap().0["latest_review"]["sequence"],
            2
        );
        assert!(review(request("handoff")).is_err());
        fs::write(
            dir.join("case-000/release-observations/000001.png"),
            b"changed",
        )
        .unwrap();
        assert!(review(request("inspect")).is_err());
        assert!(review(request("approve")).is_err());
    }
    #[test]
    fn review_requires_an_existing_registration() {
        let dir = tempfile::tempdir().unwrap();
        let request = |op| Request {
            op,
            state: dir.path(),
            robot: "Nano",
            id: None,
            expected: "",
            case: 0,
            exposure: 0,
            retry: None,
            controller: None,
            reviewer: "",
            rationale: "",
        };
        assert_eq!(review(request("list")).unwrap().0["ids"], json!([]));
        assert!(review(request("approve")).is_err());
    }
}
