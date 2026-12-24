package org.firstinspires.ftc.teamcode.biobuzz

import org.firstinspires.ftc.teamcode.helpers.Pose
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterMetadata

/*
                            Other Alliance
                |-------------------------------|
                |               +Y              |
                |               ^               |
                |               |               |
                |               |               |
                |                ----> +X       |
                |                               |
                |                               |
                |                               |
                |                               |
                |-------------------------------|

                          Our Alliance

    THETA = 0 FACING RIGHT, BOTTOM LEFT IS (0,0)
*/

// This game is symmetrical, the points are from the current alliance's perspective
// All points are in inches
object Points {
    // Key positions on the field
    val ORIGIN = Pose(0.0, 0.0)
    val LEFT_HIVE = Pose(56.25, 57.5)
    val RIGHT_HIVE = Pose(87.75, 57.5)

    val BOTTOM_LEFT_REACHABLE = Pose(8.5, 9.0)
    val BOTTOM_RIGHT_REACHABLE = Pose(135.5, 9.0)
    val TOP_RIGHT_REACHABLE = Pose(135.5, 135.0)
    val TOP_LEFT_REACHABLE = Pose(8.5, 135.0)

    // April tag positions
    fun aprilTagPosition(metadata: AprilTagClusterMetadata, cellUp: Boolean): Pose = when (metadata.name) {
        else -> Pose()
    }
}
