import Foundation
import RMMath

/// Model of `kinematics_data.json` (Stewart geometry exported from the URDF
/// by upstream's parse_urdf_for_kinematics.py).
public struct KinematicsData: Decodable, Sendable {
    public struct Motor: Decodable, Sendable {
        public let name: String
        public let branchFrame: String
        public let offset: Double
        /// 0 or 1 in the JSON; mapped to -1.0 / +1.0 at branch creation.
        public let solution: Double
        /// Row-major 4x4: transform from world to motor frame... as named by
        /// upstream. NOTE the Python wrapper passes np.linalg.inv() of this
        /// to add_branch.
        public let tMotorWorld: [[Double]]
        public let branchPosition: [Double]
        public let limits: [Double]

        enum CodingKeys: String, CodingKey {
            case name
            case branchFrame = "branch_frame"
            case offset
            case solution
            case tMotorWorld = "T_motor_world"
            case branchPosition = "branch_position"
            case limits
        }
    }

    public let motorArmLength: Double
    public let rodLength: Double
    public let headZOffset: Double
    public let motors: [Motor]

    enum CodingKeys: String, CodingKey {
        case motorArmLength = "motor_arm_length"
        case rodLength = "rod_length"
        case headZOffset = "head_z_offset"
        case motors
    }

    public static func load(from url: URL) throws -> KinematicsData {
        let data = try Data(contentsOf: url)
        return try JSONDecoder().decode(KinematicsData.self, from: data)
    }
}
