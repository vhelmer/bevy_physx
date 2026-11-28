@AGENTS.md

## Claude Code

- Use plan mode before changing the FFI layer (`-sys` crate, `backend` module) or
  anything that alters object lifecycle or schedule ordering.
- Personal, machine-local preferences belong in `CLAUDE.local.md` (git-ignored), not
  in this file.
