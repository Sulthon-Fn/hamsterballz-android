# cmake/LibOpenMPT.cmake
# Self-contained FetchContent build of libopenmpt 0.7.23 (static library `hb_openmpt`).
# Uses bundled miniz + minimp3 + project's single `hb_stb_vorbis` target so NO external
# zlib / mpg123 / ogg / vorbis system packages are required on Windows, Linux, macOS,
# or Android ARM64 NDK (supports MO3 v3 compressed MP3/Ogg samples natively).

include_guard(GLOBAL)
include(FetchContent)

set(HAMSTERBALL_OPENMPT_VERSION "0.7.23" CACHE STRING "Pinned libopenmpt release version")

FetchContent_Declare(
    libopenmpt
    URL "https://lib.openmpt.org/files/libopenmpt/src/libopenmpt-${HAMSTERBALL_OPENMPT_VERSION}+release.makefile.tar.gz"
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_MakeAvailable(libopenmpt)

set(_ompt_root "${libopenmpt_SOURCE_DIR}")

set(_ompt_sources
    # Bundled pure-C decompression & MP3 decoders (no external zlib/mpg123 needed)
    "${_ompt_root}/include/miniz/miniz.c"
    "${_ompt_root}/include/minimp3/minimp3.c"
    # Official source list matching build/android_ndk/Android.mk
    "${_ompt_root}/common/ComponentManager.cpp"
    "${_ompt_root}/common/Logging.cpp"
    "${_ompt_root}/common/mptFileIO.cpp"
    "${_ompt_root}/common/mptFileTemporary.cpp"
    "${_ompt_root}/common/mptFileType.cpp"
    "${_ompt_root}/common/mptPathString.cpp"
    "${_ompt_root}/common/mptRandom.cpp"
    "${_ompt_root}/common/mptStringBuffer.cpp"
    "${_ompt_root}/common/mptTime.cpp"
    "${_ompt_root}/common/Profiler.cpp"
    "${_ompt_root}/common/serialization_utils.cpp"
    "${_ompt_root}/common/version.cpp"
    "${_ompt_root}/libopenmpt/libopenmpt_c.cpp"
    "${_ompt_root}/libopenmpt/libopenmpt_cxx.cpp"
    "${_ompt_root}/libopenmpt/libopenmpt_impl.cpp"
    "${_ompt_root}/libopenmpt/libopenmpt_ext_impl.cpp"
    "${_ompt_root}/soundlib/AudioCriticalSection.cpp"
    "${_ompt_root}/soundlib/ContainerMMCMP.cpp"
    "${_ompt_root}/soundlib/ContainerPP20.cpp"
    "${_ompt_root}/soundlib/ContainerUMX.cpp"
    "${_ompt_root}/soundlib/ContainerXPK.cpp"
    "${_ompt_root}/soundlib/Dlsbank.cpp"
    "${_ompt_root}/soundlib/Fastmix.cpp"
    "${_ompt_root}/soundlib/InstrumentExtensions.cpp"
    "${_ompt_root}/soundlib/ITCompression.cpp"
    "${_ompt_root}/soundlib/ITTools.cpp"
    "${_ompt_root}/soundlib/Load_667.cpp"
    "${_ompt_root}/soundlib/Load_669.cpp"
    "${_ompt_root}/soundlib/Load_amf.cpp"
    "${_ompt_root}/soundlib/Load_ams.cpp"
    "${_ompt_root}/soundlib/Load_c67.cpp"
    "${_ompt_root}/soundlib/Load_dbm.cpp"
    "${_ompt_root}/soundlib/Load_digi.cpp"
    "${_ompt_root}/soundlib/Load_dmf.cpp"
    "${_ompt_root}/soundlib/Load_dsm.cpp"
    "${_ompt_root}/soundlib/Load_dsym.cpp"
    "${_ompt_root}/soundlib/Load_dtm.cpp"
    "${_ompt_root}/soundlib/Load_far.cpp"
    "${_ompt_root}/soundlib/Load_fmt.cpp"
    "${_ompt_root}/soundlib/Load_gdm.cpp"
    "${_ompt_root}/soundlib/Load_gt2.cpp"
    "${_ompt_root}/soundlib/Load_imf.cpp"
    "${_ompt_root}/soundlib/Load_it.cpp"
    "${_ompt_root}/soundlib/Load_itp.cpp"
    "${_ompt_root}/soundlib/load_j2b.cpp"
    "${_ompt_root}/soundlib/Load_mdl.cpp"
    "${_ompt_root}/soundlib/Load_med.cpp"
    "${_ompt_root}/soundlib/Load_mid.cpp"
    "${_ompt_root}/soundlib/Load_mo3.cpp"
    "${_ompt_root}/soundlib/Load_mod.cpp"
    "${_ompt_root}/soundlib/Load_mt2.cpp"
    "${_ompt_root}/soundlib/Load_mtm.cpp"
    "${_ompt_root}/soundlib/Load_mus_km.cpp"
    "${_ompt_root}/soundlib/Load_okt.cpp"
    "${_ompt_root}/soundlib/Load_plm.cpp"
    "${_ompt_root}/soundlib/Load_psm.cpp"
    "${_ompt_root}/soundlib/Load_ptm.cpp"
    "${_ompt_root}/soundlib/Load_s3m.cpp"
    "${_ompt_root}/soundlib/Load_sfx.cpp"
    "${_ompt_root}/soundlib/Load_stm.cpp"
    "${_ompt_root}/soundlib/Load_stp.cpp"
    "${_ompt_root}/soundlib/Load_symmod.cpp"
    "${_ompt_root}/soundlib/Load_ult.cpp"
    "${_ompt_root}/soundlib/Load_uax.cpp"
    "${_ompt_root}/soundlib/Load_wav.cpp"
    "${_ompt_root}/soundlib/Load_xm.cpp"
    "${_ompt_root}/soundlib/Load_xmf.cpp"
    "${_ompt_root}/soundlib/Message.cpp"
    "${_ompt_root}/soundlib/MIDIEvents.cpp"
    "${_ompt_root}/soundlib/MIDIMacros.cpp"
    "${_ompt_root}/soundlib/MixerLoops.cpp"
    "${_ompt_root}/soundlib/MixerSettings.cpp"
    "${_ompt_root}/soundlib/MixFuncTable.cpp"
    "${_ompt_root}/soundlib/ModChannel.cpp"
    "${_ompt_root}/soundlib/modcommand.cpp"
    "${_ompt_root}/soundlib/ModInstrument.cpp"
    "${_ompt_root}/soundlib/ModSample.cpp"
    "${_ompt_root}/soundlib/ModSequence.cpp"
    "${_ompt_root}/soundlib/modsmp_ctrl.cpp"
    "${_ompt_root}/soundlib/mod_specifications.cpp"
    "${_ompt_root}/soundlib/MPEGFrame.cpp"
    "${_ompt_root}/soundlib/OggStream.cpp"
    "${_ompt_root}/soundlib/OPL.cpp"
    "${_ompt_root}/soundlib/Paula.cpp"
    "${_ompt_root}/soundlib/patternContainer.cpp"
    "${_ompt_root}/soundlib/pattern.cpp"
    "${_ompt_root}/soundlib/RowVisitor.cpp"
    "${_ompt_root}/soundlib/S3MTools.cpp"
    "${_ompt_root}/soundlib/SampleFormats.cpp"
    "${_ompt_root}/soundlib/SampleFormatBRR.cpp"
    "${_ompt_root}/soundlib/SampleFormatFLAC.cpp"
    "${_ompt_root}/soundlib/SampleFormatMediaFoundation.cpp"
    "${_ompt_root}/soundlib/SampleFormatMP3.cpp"
    "${_ompt_root}/soundlib/SampleFormatOpus.cpp"
    "${_ompt_root}/soundlib/SampleFormatSFZ.cpp"
    "${_ompt_root}/soundlib/SampleFormatVorbis.cpp"
    "${_ompt_root}/soundlib/SampleIO.cpp"
    "${_ompt_root}/soundlib/Sndfile.cpp"
    "${_ompt_root}/soundlib/Snd_flt.cpp"
    "${_ompt_root}/soundlib/Snd_fx.cpp"
    "${_ompt_root}/soundlib/Sndmix.cpp"
    "${_ompt_root}/soundlib/SoundFilePlayConfig.cpp"
    "${_ompt_root}/soundlib/UMXTools.cpp"
    "${_ompt_root}/soundlib/UpgradeModule.cpp"
    "${_ompt_root}/soundlib/Tables.cpp"
    "${_ompt_root}/soundlib/Tagging.cpp"
    "${_ompt_root}/soundlib/TinyFFT.cpp"
    "${_ompt_root}/soundlib/tuningCollection.cpp"
    "${_ompt_root}/soundlib/tuning.cpp"
    "${_ompt_root}/soundlib/WAVTools.cpp"
    "${_ompt_root}/soundlib/WindowedFIR.cpp"
    "${_ompt_root}/soundlib/XMTools.cpp"
    "${_ompt_root}/soundlib/plugins/DigiBoosterEcho.cpp"
    "${_ompt_root}/soundlib/plugins/dmo/DMOPlugin.cpp"
    "${_ompt_root}/soundlib/plugins/dmo/DMOUtils.cpp"
    "${_ompt_root}/soundlib/plugins/dmo/Chorus.cpp"
    "${_ompt_root}/soundlib/plugins/dmo/Compressor.cpp"
    "${_ompt_root}/soundlib/plugins/dmo/Distortion.cpp"
    "${_ompt_root}/soundlib/plugins/dmo/Echo.cpp"
    "${_ompt_root}/soundlib/plugins/dmo/Flanger.cpp"
    "${_ompt_root}/soundlib/plugins/dmo/Gargle.cpp"
    "${_ompt_root}/soundlib/plugins/dmo/I3DL2Reverb.cpp"
    "${_ompt_root}/soundlib/plugins/dmo/ParamEq.cpp"
    "${_ompt_root}/soundlib/plugins/dmo/WavesReverb.cpp"
    "${_ompt_root}/soundlib/plugins/LFOPlugin.cpp"
    "${_ompt_root}/soundlib/plugins/PluginManager.cpp"
    "${_ompt_root}/soundlib/plugins/PlugInterface.cpp"
    "${_ompt_root}/soundlib/plugins/SymMODEcho.cpp"
    "${_ompt_root}/sounddsp/AGC.cpp"
    "${_ompt_root}/sounddsp/DSP.cpp"
    "${_ompt_root}/sounddsp/EQ.cpp"
    "${_ompt_root}/sounddsp/Reverb.cpp"
)

add_library(hb_openmpt STATIC ${_ompt_sources})

set_target_properties(hb_openmpt PROPERTIES
    C_STANDARD 17
    C_STANDARD_REQUIRED ON
    CXX_STANDARD 20
    CXX_STANDARD_REQUIRED ON
    POSITION_INDEPENDENT_CODE ON
)

target_include_directories(hb_openmpt
    PUBLIC
        "${_ompt_root}"
    PRIVATE
        "${_ompt_root}/src"
        "${_ompt_root}/common"
        "${_ompt_root}/include"
)

target_compile_definitions(hb_openmpt
    PRIVATE
        LIBOPENMPT_BUILD
        MPT_WITH_MINIZ
        MPT_WITH_MINIMP3
        MPT_WITH_STBVORBIS
        STB_VORBIS_NO_STDIO
)

# Link our single project stb_vorbis implementation (avoids duplicate symbols).
target_link_libraries(hb_openmpt PRIVATE hb_stb_vorbis)

if(WIN32)
    target_link_libraries(hb_openmpt PRIVATE bcrypt)
endif()

if(MSVC)
    target_compile_options(hb_openmpt PRIVATE /W0 /EHsc)
else()
    target_compile_options(hb_openmpt PRIVATE -w)
    target_compile_options(hb_openmpt PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-fexceptions -frtti>)
endif()

message(STATUS "[Audio] libopenmpt ${HAMSTERBALL_OPENMPT_VERSION} enabled (miniz + minimp3 + hb_stb_vorbis)")
