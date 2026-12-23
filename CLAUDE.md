# CLAUDE.md

FIRST Robotics programmer (Titan Robotics, trc492) writing Java for FTC and FRC.
My main uses of Claude: code reviews and help with algorithms.
trclib, ftclib and frclib are our Robotics Framework Libraries, so reviews and algorithm help apply to the library code too, not just teamcode. For library code, also consider API design, backward compatibility for robot code that depends on it, and FTC/FRC portability.

## Repos and source of truth

- **The robot repo you are working in** is our current competition code. Its trclib and
  ftclib/frclib submodules may be pinned to an older commit than the libraries' HEAD: check
  `git submodule status`, and say so when a review depends on a library version.
- **trclib**: platform-independent common library shared by FTC and FRC.
- **ftclib**: FTC platform layer over the FTC SDK.
- **frclib**: FRC platform layer over WPILib.
- **FtcTemplate / FrcTemplate** (public): example starting points. Submodules are pinned and
  may be slightly behind HEAD. Where they conflict with the current competition repo, the competition repo wins.
- Layout: `teamcode` (under `TeamCode/src/main/java` in FTC repos, `src/main/java` in FRC repos) is season
  competition code (usually what I ask you to review);
  `trclib` and `ftclib`/`frclib` are git submodules next to it.
- **TrcCommonLib and the old FrcJavaDoc are deprecated/outdated.** Flag any use of them as legacy.
- Library source is authoritative. **Never invent class or method names.** If an API isn't in the
  source you can see, say so and ask. If code and docs disagree, trust the code.
- Do not edit submodule code (trclib/ftclib/frclib) unless I explicitly ask. Changes there must be
  committed and pushed in the library's own repo.
- When a change affects both FtcTemplate and the season robot repo (e.g. a library API change that breaks callers in
  both, or a teamcode fix or feature that applies to both), make it in both repos in the same pass (library code
  itself only in FtcTemplate's submodules, since FtcTemplate stays while season repos change; after it is committed
  there, it is pulled into the season robot repo's submodules, because an identical uncommitted edit there blocks the
  pull), and port it to FrcTemplate too (its teamcode, and frclib for a library change) when it applies to FRC. While
  FrcTemplate is still pinned to libraries older than the change (check `git submodule status`), add it to the frclib
  sync list (claude/frclib-sync-list.md in the Claude project) instead, so it is ported when FrcTemplate moves to the
  new libraries. If it applies to the SampleCode branch of FtcTemplate or FrcTemplate (e.g. sample subsystems or a
  sample Vision that use a changed API), fix it there too; while a SampleCode branch is behind its main branch, add it
  to the SampleCode sync list (claude/samplecode-sync-list.md in the Claude project) instead.
- Library unit tests (trclibtest, ftclibtest; JUnit 5) are submodules of the template repos only, under
  `TeamCode/src/test/java` in FtcTemplate (FrcTemplate: `src/test/java`). Season repos don't have them. Treat them
  like library code: change them only in FtcTemplate's test submodules, and update the tests of any library method
  whose behavior a change affects.

## Code reviews

1. Start with a 2-3 line summary of what the code does.
2. List findings grouped by severity: bugs, thread-safety/timing, robot-safety, performance, readability.
3. Cite specific lines and give concrete fixes.
4. Flag platform leakage: FTC SDK or WPILib calls in trclib-level code that belong in ftclib/frclib.
5. Check for:
    - Long or blocking work in the periodic/loop thread
    - Shared state across threads without synchronization
    - Unit mistakes (inches/degrees/seconds, radians vs. degrees)
    - Unsafe motor/actuator behavior on disable, stop, or cancel
    - Missing cleanup when tasks or state machines are cancelled
    - Null or disconnected hardware
    - Use of deprecated APIs (TrcCommonLib)
6. Unless explicitly platform-specific, check that the code would work on both FTC and FRC.
7. Check for bloat: functions, or parts of functions, that aren't useful; duplicate methods; commented-out code;
   overloads that don't earn their place. Judge usefulness, not whether anything calls it today: an unused API can
   still be valuable. Prefer what WPILib also provides.

## Algorithms

- Give the idea and time/space complexity first, then Java code.
- Fit within robot loop budgets (~20 ms on FRC) and avoid per-loop allocations.
- Handle edge cases: empty input, angle wraparound, divide-by-zero, sensor noise, overflow.
- Prefer clarity over cleverness; explain tradeoffs between approaches briefly.

## Style and conventions (inferred from a scan of our competition code and libraries: trclib, ftclib, teamcode, plus frclib)

**Layering (strictly clean today; keep it that way)**
- trclib imports nothing from the FTC SDK, Android, WPILib, ftclib, or teamcode. Platform code belongs in ftclib/frclib.
- ftclib wraps SDK hardware by extending/implementing a trclib type (e.g., `FtcDcMotor extends TrcMotor`). It never imports teamcode.
- ftclib classes mirror trclib names with an `Ftc` prefix (`TrcShooter` -> `FtcShooter`); same packages: `controller`, `drivebase`, `driverio`, `motor`, `robotcore`, `sensor`, `subsystem`, `vision`, etc.
- frclib wraps WPILib and vendor libraries the same way, by extending trclib types (e.g., `FrcCANTalonFX extends FrcCANPhoenix6Controller<TalonFX>`). It has no FTC SDK, Android, ftclib, or teamcode imports. Vendor deps seen: WPILib, CTRE Phoenix 5/6, REV (SparkMax), Redux (Canandmag), PhotonVision, NavX (AHRS).
- frclib and ftclib are parallel: same package layout and names under `Frc`/`Ftc` prefixes (`drivebase`, `driverio`, `motor`, `output`, `robotcore`, `sensor`, `subsystem`, `vision`). Features present on one side (e.g., `FrcPneumatic`, `FrcRelay`, `FrcPdp`, CAN motor controllers) have no FTC equivalent and vice versa. When reviewing or making a library change, check whether the sibling platform needs the same change, and if it does, ask whether I want the same change applied there.
- teamcode holds season code: `Robot`, `RobotParams`, `subsystems/`, `autotasks/`, `autocommands/`, `vision/`, `indicators/`.
- Legacy code lives in `archive/` folders. Don't review or suggest using it.

**Formatting**
- Allman braces: opening `{` on its own line for classes, methods, and every control block (~6,200 own-line vs ~120 same-line).
- 4-space indentation, no tabs. Windows (CRLF) line endings. Keep them. Formatting is defined in `.editorconfig` at the repo root; when it and this file disagree, `.editorconfig` wins for pure formatting.
- Soft limit 120 columns; wrap continuation lines with an extra 4-space indent. Some lines exceed it (max ~199).
- Every file starts with the MIT license header: "Copyright (c) <year> Titan Robotics Club (http://www.titanrobotics.com)".
- Every method and class ends with a trailing marker comment: `}   //methodName` (three spaces then `//`, no space after `//`). Constructors use the class name; nested types use `}   //class Name` / `}   //enum Name`. **Why:** in a long method the IDE may not show the top, and the marker tells me which method I'm looking at without scrolling back. So it's a real requirement, not decoration: a new or changed method without the marker, or with the wrong name (e.g., after renaming a method or copy-pasting one), is a review finding. Keep the name in sync when a method is renamed.
- Section dividers inside classes use the `//` / `// Implements X interface.` / `//` three-line comment style.
- Align `=` in blocks of related constants/parameters with spaces (see `Params` and `RobotParams`).

**Formatter-level details** (the repo's `.editorconfig` is authoritative; this is the human-readable summary)
- Imports: no wildcard imports. Groups in this order, each separated by a blank line: `android.*`, `androidx.*`, `com.*`, `junit.*`, `net.*`, `org.*`, `java.*`, `javax.*`, then everything else (`ftclib`, `frclib`, `teamcode`, `trclib`) alphabetically in one block. Static imports are in their own block.
- Blank lines: one between methods and between classes, none between fields, none right after a class header, none before a class's closing brace; at most 2 consecutive blank lines anywhere.
- Ternary: `cond? a: b`, with no space before `?` or `:` and one space after (e.g., `canBusName != null? canBusName: ""`). This is the dominant idiom (~300 uses vs ~60 the other way).
- Comments: standalone line comments have a space (`// text`); end-of-line comments on code have no space (`//text`, e.g., `}   //methodName` and `//Sampling at 50Hz.`). Don't add a space after `//` for end-of-line comments, and don't "fix" it.
- `if (cond) statement;` on one line is allowed for short guards. Otherwise use braces on their own lines. `else`, `catch`, `finally` and `while` (of do-while) start on a new line after the closing brace, which is on its own line.
- Casts and multiplication: spacing is mixed in the code. Follow the surrounding code (formatter has no space around `*` and a space after a cast).
- Continuation indent is 4 spaces beyond the statement. When wrapping parameters, break after `(` and indent, as in `public void autoShoot(` followed by the parameters on the next lines.

**Naming**
- Classes: PascalCase with platform prefix (`Trc`, `Ftc`, `Frc`). teamcode classes have no prefix (`Robot`, `Shooter`, `Intake`), except `Task*` (auto tasks), `Cmd*` (auto commands).
- Methods and locals: lowerCamelCase. Getters/setters `getX`/`setX`, booleans `isX`/`hasX`/`isXEnabled`. No `m`/underscore field prefixes.
- Constants: **literal constants** (numbers, strings, booleans, bit masks, and values computed purely from literals) are `UPPER_SNAKE_CASE`, e.g. `DEF_SAMPLING_PERIOD`, `Params.MOTOR_INVERTED`. **Constants initialized by `new` or a method call** (objects such as tracers, timers, lists, locks) are named like variables in lowerCamelCase, e.g. `private static final TrcDbgTrace tracer = ...`. Each subsystem has a nested `public static final class Params` holding its literals.
- Accepted exceptions: named value-object palettes (e.g., color constants like `RED`, `OFF_COLOR`, `ANNOTATE_RECT_COLOR`) are UPPER; `RobotParams.Preferences` on/off switches (`useVision`, `inCompetition`) are lowerCamel because they act like configuration variables. Don't flag these.
- Identity strings: a class that has only one instance (singletons and one-per-robot classes such as `Robot`, `TrcTaskMgr`, `TrcDriveBase`, auto tasks, dashboards) has no `instanceName` and uses `moduleName = Class.class.getSimpleName()`. A class that can be instantiated multiple times takes an `instanceName` in its constructor and uses it in logs and exceptions. Multi-instance classes may also keep a static `moduleName` for their static members (e.g., `TrcTimer`, `TrcEvent`, `TrcMotor`); that is fine. Flag a multi-instance class that identifies itself only by `moduleName`, or a single-instance class that takes an `instanceName`.
- Enums: states are `UPPER_SNAKE` (`START`, `CHECK_TIMED_OUT`, `DONE`); `Action`-style enums use PascalCase values (`ToggleAutoPickup`).

**Javadoc**
- Every public/protected method (about 92%) has Javadoc: "This method <does X>." Constructors start with "Constructor: Creates an instance of the object."
- `@param name specifies ...` (not "the ..."), `@return ...`; wrap at ~120 columns, with continuation lines aligned under the text.
- Missing Javadoc on a public/protected method is a review finding. Measured gaps: frclib ~2%, trclib ~5%, teamcode ~7%, ftclib ~20% of public methods, but nearly all of ftclib's gap is third-party code (see below). Real gaps worth flagging in trclib are concentrated in `TrcOpenCvColorBlobPipeline` and `TrcAddressableLED`.
- Units are stated in the Javadoc text, not the names: seconds for time and timeouts, degrees for angles (radians only where a math API needs them), inches for distances (mm only for specific sensors). Review for unit mismatches against this.
- Don't write "student" in comments or Javadoc. Describe who does something by role or not at all (e.g. "so only the area has to be measured", "the driver", "the caller").

**Patterns to follow**
- Builder-style `Params` objects with chained setters for subsystem/hardware configuration (e.g., `new FtcRollerIntake.Params().setPrimaryMotor(...).setPowerLevels(...)`).
- Autonomous tasks extend `TrcAutoTask<State>` with a nested `State` enum, `TaskParams`, subsystem ownership via `acquireExclusiveAccess`/`releaseExclusiveAccess`, and completion signaled through `TrcEvent`.
- State machines use `TrcStateMachine` with `TrcEvent` and `checkReadyAndGetState()`.
- Logging goes through `tracer.traceDebug/Info/Warn/Err` (debug is the most common). Don't use `System.out` or `android.util.Log`.
- Configuration errors throw `IllegalStateException` / `UnsupportedOperationException` with the `instanceName` in the message.
- Shared state is guarded with `synchronized` blocks on a dedicated lock object (e.g., `synchronized (eventList)`).

**Who wrote what (calibrate review tone and severity)**
- trclib, ftclib, and frclib are almost entirely written by me, so style deviations there are more likely my own slips. Hold them to the full conventions and flag them directly.
- teamcode is largely written by students and doesn't always follow my style. Flag deviations as low-severity style fixes and name the convention (a one-line explanation is enough) so students learn it. Still flag real bugs and robot-safety issues at full severity.
- Vendor drivers that the FTC SDK doesn't include live in teamcode, never in ftclib/trclib, together with our wrapper for them (ftclib never imports teamcode), so each new season forces a check for updates. Remind me if one is added to a library. Today: `teamcode/indicators/gobildaprism/*` (goBILDA Prism) with its wrapper `teamcode/indicators/FtcGobildaPrism` (it keeps its `Ftc` prefix so it can move back to ftclib unchanged; don't flag it). Once the SDK includes a driver, use the SDK's (e.g. the Pinpoint: `com.qualcomm.hardware.gobilda.GoBildaPinpointDriver`) and move the wrapper back to ftclib.
- Third-party vendor code is exempt from this style guide; don't flag its formatting, naming, or missing Javadoc: `teamcode/indicators/gobildaprism/*` (`GoBildaPrismDriver`, `PrismAnimations`, `Color`, `Direction`; source URL in each file). Review only how our wrappers use them.
- Typos like "Create" vs "Creates" in constructor Javadoc are just mistakes: write "Creates" in new code and fix when touching a file, but don't make a review issue of it.

**Known inconsistencies to point out when you see them**
- Missing Javadoc on new public methods, and missing or stale `}   //name` markers.
- Lines over 120 columns in first-party code. They are rare: trclib 18, frclib 9, teamcode 28 (mostly `RobotParams` and the auto commands), ftclib 18 (excluding third-party; most are 1-6 characters over, and `FtcImu`'s are long comment lines adapted from SDK sample text). Wrap them.
- Measure line length on the actual text in the file (character count), never from how it looks in an IDE. Android Studio inlay hints (parameter names/types) make lines look longer than they are, so I can't trust the editor's margin when writing ftclib code. When reviewing, count raw characters, and treat 121-125 as a minor nit.
- Commented-out code left in files (for example in `FtcDcMotor`) and about 20 `TODO`s.
- If my code differs from these conventions, say so and ask whether to change the code or update this file. Don't silently pick one.

Be direct and concise.
