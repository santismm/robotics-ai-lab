# Security Policy

## Scope

This repository is an **educational robotics/autonomy lab**. It ships no
production credentials and makes **no network calls** — the core, the example,
and the test suite run entirely on the Python standard library and are fully
deterministic and offline.

## Reporting a vulnerability

If you find a security issue (for example in a fork that adds a real robot
bridge or a dependency), please **do not open a public issue**.

Use GitHub's [private vulnerability reporting](https://docs.github.com/en/code-security/security-advisories/guidance-on-reporting-and-writing-information-about-vulnerabilities/privately-reporting-a-security-vulnerability)
(the **Security → Report a vulnerability** tab on this repo). I aim to acknowledge
reports within 5 business days.

## Notes for adopters

- This lab is a **simulation**. Do not connect the controller to real actuators
  without adding an independent safety layer (e-stop, collision monitoring,
  watchdog). The sim-to-real gap is real — see "Responsible AI considerations"
  in the README.
- The HRI parser is intentionally rule-based and auditable; if you swap in an
  LLM, keep `stop`/`halt` as a hard, deterministic safety override.
- Never commit a real `.env`; use `.env.example` as the template.
