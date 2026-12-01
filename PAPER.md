# The `paper` branch

Our fork of [larsbrubaker/manifold-sharp](https://github.com/larsbrubaker/manifold-sharp), based on upstream `5cd98a6`
(plus `a13abf7`, which lets `global.json` roll forward to SDK 11). Our Revit add-in runs on .NET Framework 4.8 for
Revit 2022-2024 and on net8/net10 for Revit 2025-2027. So `ManifoldSharp/ManifoldSharp.csproj` builds
`netstandard2.0;net10.0`. **No algorithm, constant, tolerance or public API is changed.** Both targets compute the same
numbers, and the net10.0 test suite runs the same backport code that ships to net48.

## What changes versus upstream

| File | Change |
|---|---|
| `ManifoldSharp/ManifoldSharp.csproj` | `TargetFrameworks` `netstandard2.0;net10.0`; the netstandard2.0-only packages below; `IsAotCompatible` only on net8+ (NETSDK1210) |
| `ManifoldSharp/NetStandardCompat.cs` (new) | The pieces netstandard2.0 lacks that Polyfill does not supply. C# 14 static extension members (`Math.CopySign`/`ILogB`, `BitOperations.*ZeroCount`, `Interlocked.Add(ulong/uint)`, `BigInteger.GetBitLength`/`TryWriteBytes`, `HashCode.AddBytes`, ...). On net10 the BCL's own members always win, so these are never bound there. Also stand-in types `Int128`, `UInt128`, `PriorityQueue<,>` and `ReferenceEqualityComparer` in namespace `ManifoldSharp`, which shadow System's on **both** targets |
| `ManifoldSharp/Sdf.HashTable.cs` | `EdgeVertArray`: seven fields and an indexer instead of `[InlineArray(7)]` |
| `ManifoldSharp/Types.cs` | `KTwoPi = 2 * Math.PI` instead of `Math.Tau`. Doubling is exact, so this is the same double bit for bit |
| `ManifoldSharp/DeterministicMath.cs`, `ManifoldSharp/Progress.cs` | One XML-doc `cref` each becomes `<c>`, because the member does not exist on netstandard2.0 (CS1574 under TreatWarningsAsErrors) |

The approach and most of `NetStandardCompat.cs` come from RevGen's backport of the same upstream commit. RevGen's copy
dropped CrossSection and Clipper2; this branch keeps both. In the end CrossSection needed no change.

### Why the stand-in types are unconditional

- `PriorityQueue<,>` is a port of the BCL's quaternary heap (Arity 4) with the same MoveUp/MoveDown tie rules. So the
  dequeue order is the BCL's, ties included. The earclipper and `CsgTree.BatchUnion` depend on that order.
- `Int128`/`UInt128` hold two's complement in two `ulong`s. They are value types, as the robust engine's `stackalloc`
  needs. They are used only by `IntPred`'s exact-integer tier, where every operation is exact integer arithmetic
  (+, -, *, shifts, compares, narrowing to long), so the result equals System.Int128's. The `Int128 -> double`
  conversion is left out: nothing uses it, and RevGen's version rounded twice.
- `ReferenceEqualityComparer` hashes with `RuntimeHelpers.GetHashCode`, as the BCL's does. It backs a probe-only
  dictionary.

## Packages (netstandard2.0 only, conditioned on the TFM)

| Package | Version | Why |
|---|---|---|
| `Polyfill` | 11.4.1, `PrivateAssets="all"`, `PolyUseEmbeddedAttribute=true` | Source-only copies of newer BCL members and attributes (`UnscopedRef`, `CallerArgumentExpression`, span overloads, ...). Nothing ships. The embedded attribute keeps them invisible to `InternalsVisibleTo` friends |
| `System.Memory` | 4.5.5 | `Span<T>`, `ReadOnlySpan<T>`, `stackalloc` into spans |
| `System.Buffers` | 4.5.1 | Dependency of System.Memory, pinned to the version Revit 2022-2024 hosts load |
| `System.Runtime.CompilerServices.Unsafe` | 6.0.0 | `Unsafe.As`, used by the `Interlocked.Add(ulong)` shim |
| `Microsoft.Bcl.HashCode` | 1.1.1 | `System.HashCode` (the exact backend's `BigRational` hash) |

`Clipper2` `[1.5.4]` is unchanged and serves both targets.

## `#if` sites

**None.** Every backport runs on both targets.

## Tests

`ManifoldSharp.Tests` stays on net10.0 only. It builds against the backported library with 0 warnings and 0 errors.
Whether TUnit 1.63.0 can also target net48 is not settled: reading the local NuGet cache was refused in the session
that did this port.

## Rebasing on a new upstream

1. `git rebase <new-upstream>` onto the `paper` branch. Conflicts land in the five files above.
2. `dotnet build ManifoldSharp/ManifoldSharp.csproj -c Release`. New netstandard2.0 errors mean upstream used another
   net5+ API. Add it to `NetStandardCompat.cs` as an extension member, or as a stand-in type that is bit-identical to
   the BCL's. Avoid `#if`, and list any `#if` you cannot avoid in the section above.
3. A stand-in type must reproduce the BCL's observable behaviour exactly: tie order, wrapping, rounding.
4. Build `ManifoldSharp.Tests` and run `ManifoldSharp.Tests/bin/Release/net10.0/ManifoldSharp.Tests.exe`. The totals
   must match upstream: on `5cd98a6` that is 1000 total, 990 passed, 10 skipped, 0 failed.
