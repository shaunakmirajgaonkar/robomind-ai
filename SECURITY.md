# Security Policy

## Supported Versions

This is an educational/engineering project without formal version support.
Security fixes are applied to the `main` branch on a best-effort basis.

## Reporting a Vulnerability

If you discover a security vulnerability (e.g. SQL injection, unsafe
deserialization of grid/estimate JSON input, credential exposure), please
report it privately rather than opening a public issue.

Contact: mirajgaonkarshaunak@gmail.com

Please include:
- A description of the vulnerability
- Steps to reproduce
- Potential impact

We'll acknowledge reports within a reasonable timeframe and work on a fix.

## Notes on This Project's Security & Scope Model

RoboMind AI is designed to run 100% locally:
- No navigation data, sensor readings, or grid layouts are sent to
  external/cloud services.
- All data is stored only in your local PostgreSQL instance.
- Database credentials are read from environment variables — never commit a
  `.env` file with real credentials (see `.gitignore`).
- This project implements navigation *decision-making algorithms* only —
  it does not include ROS2, Isaac Sim, or physical-robot integration. If
  you extend it to control real hardware, you are responsible for adding
  appropriate safety interlocks, emergency stops, and validation before any
  of this logic is allowed to command a real robot — the `stop`/`steer_*`
  decisions here are illustrative reactive logic, not a safety-certified
  control system.
- This project has not undergone a formal security audit and should not be
  deployed to production or exposed to the public internet without
  additional hardening (authentication, input validation, rate limiting, TLS, etc.).
