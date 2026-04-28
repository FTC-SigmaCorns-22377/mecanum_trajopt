with open("../../TeamCode/src/main/java/sigmacorns/control/ltv/MecanumLTVBridge.kt", "r") as f:
    kt = f.read()

kt = kt.replace(
    '    @JvmStatic external fun nativeLoadTrajectory(handle: Long, samples: DoubleArray, nSamples: Int, dt: Double): Int\n',
    '''    @JvmStatic external fun nativeLoadTrajectory(handle: Long, samples: DoubleArray, nSamples: Int, dt: Double): Int

    @JvmStatic external fun nativeSetTrajectory(handle: Long, trajHandle: Int): Boolean\n'''
)

with open("../../TeamCode/src/main/java/sigmacorns/control/ltv/MecanumLTVBridge.kt", "w") as f:
    f.write(kt)

with open("../../TeamCode/src/main/java/sigmacorns/control/ltv/LTVClient.kt", "r") as f:
    kt = f.read()

kt = kt.replace('''    fun loadTrajectory(traj: TrajoptTrajectory) {
        val samples = traj.samples
        val flat = DoubleArray(samples.size * 7)
        for (i in samples.indices) {
            val s = samples[i]
            val offset = i * 7
            flat[offset + 0] = s.timestamp  // t
            flat[offset + 1] = s.x          // px
            flat[offset + 2] = s.y          // py
            flat[offset + 3] = s.heading    // theta
            flat[offset + 4] = s.vx         // vx
            flat[offset + 5] = s.vy         // vy
            flat[offset + 6] = s.omega      // omega
        }
        numWindows = MecanumLTVBridge.nativeLoadTrajectory(handle, flat, samples.size, dtSeconds)
        numVars = MecanumLTVBridge.nativeNumVars(handle)
    }''',
'''    fun loadTrajectory(traj: TrajoptTrajectory): Int {
        val samples = traj.samples
        val flat = DoubleArray(samples.size * 7)
        for (i in samples.indices) {
            val s = samples[i]
            val offset = i * 7
            flat[offset + 0] = s.timestamp  // t
            flat[offset + 1] = s.x          // px
            flat[offset + 2] = s.y          // py
            flat[offset + 3] = s.heading    // theta
            flat[offset + 4] = s.vx         // vx
            flat[offset + 5] = s.vy         // vy
            flat[offset + 6] = s.omega      // omega
        }
        val trajHandle = MecanumLTVBridge.nativeLoadTrajectory(handle, flat, samples.size, dtSeconds)
        numVars = MecanumLTVBridge.nativeNumVars(handle)
        return trajHandle
    }

    fun setTrajectory(trajHandle: Int) {
        MecanumLTVBridge.nativeSetTrajectory(handle, trajHandle)
        numWindows = MecanumLTVBridge.nativeNumWindows(handle)
    }''')

with open("../../TeamCode/src/main/java/sigmacorns/control/ltv/LTVClient.kt", "w") as f:
    f.write(kt)
