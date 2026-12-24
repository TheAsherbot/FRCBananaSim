# Sample Robots

Robots in this folder are tracked in git on purpose, so new teams can open a
known-good example without exporting their own CAD first. Everything else
under `Resources/Robots/` is gitignored and stays on your machine.

To add a sample, put the robot folder here (manifest, sidecar, materials,
and its meshes) and keep it small. A sample should load cleanly in Main,
the SidecarConfigurator, and MechanismBench, and its sidecar should be a
finished example worth copying, not a work in progress.
