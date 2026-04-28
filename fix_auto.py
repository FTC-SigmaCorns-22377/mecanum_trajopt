import re
with open("../../TeamCode/src/main/java/sigmacorns/opmode/auto/Auto15CloseRed.kt", "r") as f:
    kt = f.read()

kt = kt.replace(
'''        val trajectories = buildList {
            add(requireTrajectory("ShootPreload"))
            add(requireTrajectory("ShootRow1"))
            add(requireTrajectory("ShootRow2"))
            TrajoptLoader.loadTrajectory(projectFile, "GoToGate1")?.let(::add)
            add(requireTrajectory("ShootGate1"))
            TrajoptLoader.loadTrajectory(projectFile, "GoToGate2")?.let(::add)
            TrajoptLoader.loadTrajectory(projectFile, "ShootGate2")?.let(::add)
        }

        val initialSample = trajectories.first().getInitialSample()
            ?: throw IllegalStateException("Trajectory has no samples")

        io.setPosition(initialSample.pos)

        val robot = Robot(io, blue = false, useNativeAim = true)
        robot.init(initialSample.pos, apriltagTracking = false)
        robot.aimTurret = true
        robot.aimFlywheel = false

        waitForStart()

        val job = robot.scope.launch {
            robot.aimFlywheel = true

            trajectories.forEachIndexed { i, traj ->
                val isPreload = traj.name == "ShootPreload"
                runTrajectoryWithIntakeShoot(robot, traj, enableIntake = !isPreload)''',
'''        val trajectories = buildList {
            add(requireTrajectory("ShootPreload"))
            add(requireTrajectory("ShootRow1"))
            add(requireTrajectory("ShootRow2"))
            TrajoptLoader.loadTrajectory(projectFile, "GoToGate1")?.let(::add)
            add(requireTrajectory("ShootGate1"))
            TrajoptLoader.loadTrajectory(projectFile, "GoToGate2")?.let(::add)
            TrajoptLoader.loadTrajectory(projectFile, "ShootGate2")?.let(::add)
        }

        val initialSample = trajectories.first().getInitialSample()
            ?: throw IllegalStateException("Trajectory has no samples")

        io.setPosition(initialSample.pos)

        val robot = Robot(io, blue = false, useNativeAim = true)
        robot.init(initialSample.pos, apriltagTracking = false)
        robot.aimTurret = true
        robot.aimFlywheel = false

        val loadedTrajectories = trajectories.map { traj ->
            val solveStart = robot.io.time()
            val handle = robot.ltv.loadTrajectory(traj)
            val solveTime = robot.io.time() - solveStart
            println("Solving path ${traj.name} took: ${solveTime.inWholeMilliseconds} ms")
            traj to handle
        }

        waitForStart()

        val job = robot.scope.launch {
            robot.aimFlywheel = true

            loadedTrajectories.forEachIndexed { i, (traj, handle) ->
                val isPreload = traj.name == "ShootPreload"
                runTrajectoryWithIntakeShoot(robot, traj, handle, enableIntake = !isPreload)''')

kt = kt.replace(
'''    private suspend fun runTrajectoryWithIntakeShoot(
        robot: Robot,
        traj: TrajoptTrajectory,
        enableIntake: Boolean,
    ) {
        val solveStart = robot.io.time()
        robot.ltv.loadTrajectory(traj)
        val solveTime = robot.io.time() - solveStart
        println("Solving path ${traj.name} took: ${solveTime.inWholeMilliseconds} ms")

        val isGoToGate = traj.name.startsWith("GoToGate", ignoreCase = true)''',
'''    private suspend fun runTrajectoryWithIntakeShoot(
        robot: Robot,
        traj: TrajoptTrajectory,
        handle: Int,
        enableIntake: Boolean,
    ) {
        robot.ltv.setTrajectory(handle)

        val isGoToGate = traj.name.startsWith("GoToGate", ignoreCase = true)''')

with open("../../TeamCode/src/main/java/sigmacorns/opmode/auto/Auto15CloseRed.kt", "w") as f:
    f.write(kt)
