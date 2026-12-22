Contributing
============

Issues and pull requests are welcome.

## What belongs here

Decoders for digital modes that take their signal from ka9q-radio's *radiod* and send out text, metadata
and audio streams. Recording, uploading and anything else done with those streams belongs in other tools.

## A new mode

- It is a daemon of its own, named after the mode, with its own man page and `docs/<name>.md`. Code that
  two modes share goes in `libdigital.a`; nothing is merged into one big program.
- It installs as the others do: the `radio` user, `/etc/radio`, a systemd template unit named after the
  input group, and an example *radiod* section under `config/examples/fragments/`.

## What every change needs

- **Self-tests.** `make test` must cover it, with no recording and no *radiod* needed, and must pass.
- **A test on real signals** for anything that changes what is decoded: on the air, or on recordings off
  the air. Say what was tested, and what was not, in the mode's doc where the others do.
- **A clean build**: no warnings from gcc or clang, on Linux and on macOS.
- **Sources you may use.** Code and tables may come only from projects whose licence is compatible with
  GPL-3. Credit the project, its author and its licence in a comment beside the borrowed part and in the
  commit message, and keep any notice it requires. Compute a table from its definition when that is easy.
  Cite standards by clause; do not copy their text.
- **A changelog line** in `CHANGES.md` when a log line, the metadata or a stream's format changes.

## Style

ka9q-radio's: plain C (gnu11), two-space indent, `//` comments, `){` on the same line, snake_case names. A
new file starts with a few `//` lines saying what it is, then a `// Copyright` line with the year and your
name. The licence is GPL-3.0-or-later; add no licence text to files.
