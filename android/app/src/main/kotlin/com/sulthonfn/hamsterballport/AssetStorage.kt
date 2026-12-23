package com.sulthonfn.hamsterballport

import android.content.Context
import android.net.Uri
import java.io.BufferedInputStream
import java.io.File
import java.io.FileOutputStream
import java.util.Locale
import java.util.zip.ZipInputStream

object AssetStorage {
    private const val REQUIRED_LEVEL = "LevelCascade.MESHWORLD"
    private const val REQUIRED_SPHERE_MESH = "Sphere.MESH"

    private val CANONICAL_TOP_DIRS = mapOf(
        "levels" to "Levels",
        "meshes" to "Meshes",
        "textures" to "Textures",
        "textureshd" to "TexturesHD",
        "data" to "Data",
        "fonts" to "Fonts",
        "music" to "Music",
        "sounds" to "Sounds"
    )

    private val CANONICAL_ROOT_FILES = mapOf(
        "racedata.xml" to "RaceData.xml",
        "jukebox.xml" to "Jukebox.xml"
    )

    data class ValidationResult(
        val isComplete: Boolean,
        val missingItems: List<String>
    )

    data class ExtractSummary(
        val filesExtracted: Int,
        val bytesExtracted: Long,
        val skippedEntries: Int
    )

    /** Matches SDL_GetPrefPath("SulthonFn", "HamsterballPort") + "assets/" on Android. */
    fun assetsDir(context: Context): File = File(context.filesDir, "assets")

    fun validateAssets(context: Context): ValidationResult {
        val root = assetsDir(context)
        val missing = mutableListOf<String>()

        val levelsDir = findChildDirCaseInsensitive(root, "Levels")
        val cascadeFile = levelsDir?.let { findChildFileCaseInsensitive(it, REQUIRED_LEVEL) }
        if (cascadeFile == null || cascadeFile.length() <= 0L) {
            missing.add("Levels/$REQUIRED_LEVEL")
        }

        val meshesDir = findChildDirCaseInsensitive(root, "Meshes")
        val sphereFile = meshesDir?.let { findChildFileCaseInsensitive(it, REQUIRED_SPHERE_MESH) }
        if (sphereFile == null || sphereFile.length() <= 0L) {
            missing.add("Meshes/$REQUIRED_SPHERE_MESH")
        }

        val texturesDir = findChildDirCaseInsensitive(root, "Textures")
        val hasTextureFile = texturesDir?.listFiles()?.any { it.isFile && it.length() > 0L } == true
        if (!hasTextureFile) {
            missing.add("Textures/ (minimal 1 file tekstur)")
        }

        val raceDataFile = findChildFileCaseInsensitive(root, "RaceData.xml")
        if (raceDataFile == null || raceDataFile.length() <= 0L) {
            missing.add("RaceData.xml")
        }

        val fontsDir = findChildDirCaseInsensitive(root, "Fonts")
        val hasFontDesc = fontsDir?.let { dir ->
            val preferred = findChildDirCaseInsensitive(dir, "ShowcardGothic72")
                ?.let { findChildFileCaseInsensitive(it, "font.description") }
            val anyFont = dir.listFiles()?.any { sub ->
                sub.isDirectory && findChildFileCaseInsensitive(sub, "font.description")?.length()?.let { it > 0L } == true
            } == true
            (preferred != null && preferred.length() > 0L) || anyFont
        } == true
        if (!hasFontDesc) {
            missing.add("Fonts/ (minimal font.description)")
        }

        return ValidationResult(
            isComplete = missing.isEmpty(),
            missingItems = missing
        )
    }

    fun extractZip(
        context: Context,
        zipUri: Uri,
        onProgress: (filesExtracted: Int, bytesExtracted: Long, currentEntry: String) -> Unit
    ): ExtractSummary {
        val targetRoot = assetsDir(context)
        if (!targetRoot.exists() && !targetRoot.mkdirs()) {
            throw IllegalStateException("Gagal membuat direktori aset: ${targetRoot.absolutePath}")
        }
        val canonicalRootPrefix = targetRoot.canonicalPath + File.separator

        var filesExtracted = 0
        var bytesExtracted = 0L
        var skippedEntries = 0
        var lastCallbackMs = 0L
        val buffer = ByteArray(64 * 1024)

        val inputStream = context.contentResolver.openInputStream(zipUri)
            ?: throw IllegalStateException("Tidak dapat membuka file ZIP yang dipilih.")

        inputStream.use { raw ->
            ZipInputStream(BufferedInputStream(raw)).use { zis ->
                while (true) {
                    val entry = zis.nextEntry ?: break
                    val normalizedRel = normalizeZipPath(entry.name, entry.isDirectory)
                    if (normalizedRel == null) {
                        skippedEntries++
                        zis.closeEntry()
                        continue
                    }

                    val outFile = File(targetRoot, normalizedRel)
                    val outCanonical = outFile.canonicalPath
                    if (!outCanonical.startsWith(canonicalRootPrefix)) {
                        skippedEntries++
                        zis.closeEntry()
                        continue
                    }

                    if (entry.isDirectory) {
                        if (!outFile.exists()) {
                            outFile.mkdirs()
                        }
                        zis.closeEntry()
                        continue
                    }

                    val parent = outFile.parentFile
                    if (parent != null && !parent.exists() && !parent.mkdirs()) {
                        throw IllegalStateException("Gagal membuat folder: ${parent.absolutePath}")
                    }

                    FileOutputStream(outFile).use { fos ->
                        while (true) {
                            val read = zis.read(buffer)
                            if (read <= 0) break
                            fos.write(buffer, 0, read)
                            bytesExtracted += read.toLong()
                        }
                    }

                    filesExtracted++
                    zis.closeEntry()

                    val nowMs = System.currentTimeMillis()
                    if (filesExtracted == 1 || filesExtracted % 10 == 0 || nowMs - lastCallbackMs >= 150L) {
                        lastCallbackMs = nowMs
                        onProgress(filesExtracted, bytesExtracted, normalizedRel)
                    }
                }
            }
        }

        // Normalize single extra wrapper directory if no known root folders landed at top-level.
        flattenSingleWrapperIfNeeded(targetRoot)

        return ExtractSummary(
            filesExtracted = filesExtracted,
            bytesExtracted = bytesExtracted,
            skippedEntries = skippedEntries
        )
    }

    /**
     * Normalizes a ZIP entry path safely (prevents Zip-Slip) and maps known asset directories
     * (Levels/, Meshes/, Textures/, etc.) directly under assetsDir regardless of wrapper folders
     * or casing inside the ZIP.
     */
    private fun normalizeZipPath(rawName: String, isDirectory: Boolean): String? {
        val cleaned = rawName.replace('\\', '/').trimStart('/')
        if (cleaned.isEmpty()) return null

        val rawSegments = cleaned.split('/').filter { it.isNotEmpty() && it != "." }
        if (rawSegments.isEmpty()) return null
        if (rawSegments.any { it == ".." }) return null
        if (rawSegments[0].equals("__MACOSX", ignoreCase = true)) return null

        // Only match canonical top-level names against directory segments so a file
        // cannot accidentally be rewritten as a folder.
        val dirSegmentCount = if (isDirectory) rawSegments.size else rawSegments.size - 1
        var knownDirIdx = -1
        for (i in 0 until dirSegmentCount) {
            if (CANONICAL_TOP_DIRS.containsKey(rawSegments[i].lowercase(Locale.ROOT))) {
                knownDirIdx = i
                break
            }
        }
        if (knownDirIdx >= 0) {
            val canonicalTop = CANONICAL_TOP_DIRS[rawSegments[knownDirIdx].lowercase(Locale.ROOT)]!!
            val tail = rawSegments.subList(knownDirIdx + 1, rawSegments.size)
            return (listOf(canonicalTop) + tail).joinToString("/")
        }

        // Map root XML configs (RaceData.xml, Jukebox.xml) directly to assetsDir even when
        // the ZIP wraps everything inside a single parent folder (SPEC_M3.md §3.3).
        if (!isDirectory) {
            val lastSegLower = rawSegments.last().lowercase(Locale.ROOT)
            val canonicalRootFile = CANONICAL_ROOT_FILES[lastSegLower]
            if (canonicalRootFile != null) {
                return canonicalRootFile
            }
        }

        return rawSegments.joinToString("/")
    }

    private fun flattenSingleWrapperIfNeeded(targetRoot: File) {
        val hasKnownRoot = targetRoot.listFiles()?.any {
            it.isDirectory && CANONICAL_TOP_DIRS.containsKey(it.name.lowercase(Locale.ROOT))
        } == true
        if (hasKnownRoot) return

        val children = targetRoot.listFiles()?.filter { !it.name.startsWith(".") } ?: return
        if (children.size == 1 && children[0].isDirectory) {
            val wrapper = children[0]
            val nested = wrapper.listFiles() ?: return
            for (item in nested) {
                val dest = File(targetRoot, item.name)
                if (!dest.exists()) {
                    item.renameTo(dest)
                }
            }
            if (wrapper.listFiles().isNullOrEmpty()) {
                wrapper.delete()
            }
        }
    }

    private fun findChildDirCaseInsensitive(parent: File, targetName: String): File? {
        if (!parent.isDirectory) return null
        val direct = File(parent, targetName)
        if (direct.isDirectory) return direct
        return parent.listFiles()?.firstOrNull {
            it.isDirectory && it.name.equals(targetName, ignoreCase = true)
        }
    }

    private fun findChildFileCaseInsensitive(parent: File, targetName: String): File? {
        if (!parent.isDirectory) return null
        val direct = File(parent, targetName)
        if (direct.isFile) return direct
        return parent.listFiles()?.firstOrNull {
            it.isFile && it.name.equals(targetName, ignoreCase = true)
        }
    }
}
