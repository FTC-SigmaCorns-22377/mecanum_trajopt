import re
with open("../../deps/mecanum_LTV_OCP/src/mecanum_ltv_jni.cpp", "r") as f:
    cpp = f.read()

cpp += '''
JNIEXPORT jboolean JNICALL
Java_sigmacorns_control_ltv_MecanumLTVBridge_nativeSetTrajectory(
    JNIEnv* env, jclass, jlong handle, jint trajHandle)
{
    if (!check_handle(env, handle)) return false;
    return from_handle(handle)->setTrajectory(trajHandle);
}
'''
with open("../../deps/mecanum_LTV_OCP/src/mecanum_ltv_jni.cpp", "w") as f:
    f.write(cpp)
