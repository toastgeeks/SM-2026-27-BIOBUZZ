package org.firstinspires.ftc.teamcode.auto

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.auto.route.*

/**
 * Mirror of Wait Shoot Park Red. Start in D6 against the far wall, facing it. Wait 5 s, shoot,
 * then PARK in F, halfway between rows 5 and 6.
 */
@Autonomous(name = "Wait Shoot Park Blue", group = "Auto")
class WaitShootParkBlue : RouteAuto(
    route(start = D6 against FAR, facing = FAR) {
        wait(5000)
        shoot(velocity = 1137, feedSeconds = 3)
        driveTo(D5, facing = BLUE)
        // Halfway between rows 5 and 6. Touching the wall at the end is a penalty.
        driveTo((F / R5_6).offWall(BLUE, gap = 6))
    },
)
