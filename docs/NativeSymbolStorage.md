# Native symbol storage

The SDK's `Directory.Build.targets` filters the Windows SkiaSharp and HarfBuzzSharp vendor PDBs when a project in this checkout references them. The current SDK projects do not need those rendering packages. Historical QuantumDynamix application and interface artifacts still use them. Keep those launch directories and their dependency manifests until the owner approves a separate cleanup.

Use `C:\DEV1\NativeSymbols` as the indexed debugger store. Canonical PDBs are independent files. Older launch paths that require a vendor PDB share separate hard-link anchors. Preserve package feeds, managed C# PDBs, benchmark evidence, published SDK verification, and all native DLLs. Do not copy over an existing hard-linked PDB.

Use `-p:CopyVendorNativeDebugSymbols=true` when a build needs local vendor symbols and pass a fresh `--artifacts-path`. Point the debugger at the shared store for native debugging of ordinary builds. The opt-in refuses to overwrite existing vendor PDBs.

The shared Python maintenance tools and command examples live in the neighboring ProjectPD checkout at `C:\DEV1\ProjectPD\tools\NativeSymbolStorage\README.md`. They can audit both checkouts in one run. Record the exact manifest and approved SHA-256 before applying any cleanup.
