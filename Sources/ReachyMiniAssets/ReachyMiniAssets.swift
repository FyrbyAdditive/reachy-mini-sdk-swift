import Foundation

/// Accessors for assets vendored from the upstream `reachy_mini` Python package
/// (see VENDORED.md for provenance and pinned revisions).
public enum ReachyMiniAssets {
    /// The bundle containing all vendored resources.
    public static var bundle: Bundle { Bundle.module }

    /// URL of `kinematics_data.json` (Stewart platform geometry exported from the URDF).
    public static var kinematicsDataURL: URL {
        url(forResource: "kinematics_data", withExtension: "json")
    }

    /// URL of `hardware_config.yaml` (motor IDs, offsets, EEPROM limits, PID gains).
    public static var hardwareConfigURL: URL {
        url(forResource: "hardware_config", withExtension: "yaml", subdirectory: "config")
    }

    /// URL of a bundled sound file, e.g. `soundURL(named: "wake_up")`.
    public static func soundURL(named name: String) -> URL? {
        bundle.url(forResource: name, withExtension: "wav", subdirectory: "sounds")
    }

    /// Root directory of the vendored robot descriptions (`mjcf/`, `urdf/`).
    public static var descriptionsURL: URL {
        guard let url = bundle.url(forResource: "descriptions", withExtension: nil) else {
            fatalError("vendored descriptions/ missing from ReachyMiniAssets bundle")
        }
        return url
    }

    /// The MuJoCo scene file used by the simulation backend.
    public static var mjcfSceneURL: URL {
        descriptionsURL.appending(path: "reachy_mini/mjcf/scene.xml")
    }

    private static func url(forResource name: String, withExtension ext: String, subdirectory: String? = nil) -> URL {
        guard let url = bundle.url(forResource: name, withExtension: ext, subdirectory: subdirectory) else {
            fatalError("vendored resource \(name).\(ext) missing from ReachyMiniAssets bundle")
        }
        return url
    }
}
