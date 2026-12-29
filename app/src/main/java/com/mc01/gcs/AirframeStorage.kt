package com.mc01.gcs

import android.content.Context
import com.google.gson.GsonBuilder
import java.io.File
import java.io.FileInputStream
import java.io.FileOutputStream
import java.io.InputStreamReader
import java.io.OutputStreamWriter
import java.util.zip.GZIPInputStream
import java.util.zip.GZIPOutputStream

internal data class SavedAirframeBundle(
    val version: Int = 1,
    val cadLabState: CadLabState = CadLabState(),
    val testedAirframe: TestedAirframeProfile? = null
)

internal object AirframeStorage {
    private const val FILE_NAME = "saved_airframe_v1.json.gz"
    private val lock = Any()
    private val gson = GsonBuilder()
        .serializeSpecialFloatingPointValues()
        .create()

    private fun targetFile(context: Context): File = File(context.filesDir, FILE_NAME)

    fun hasPersistableContent(cad: CadLabState, tested: TestedAirframeProfile?): Boolean {
        return tested != null ||
            cad.importedRawMesh != null ||
            cad.assemblyParts.isNotEmpty() ||
            cad.topSil != null ||
            cad.sideSil != null
    }

    fun save(context: Context, cad: CadLabState, tested: TestedAirframeProfile?): Boolean {
        synchronized(lock) {
            val outFile = targetFile(context)
            if (!hasPersistableContent(cad, tested)) {
                if (outFile.exists()) outFile.delete()
                return true
            }
            return runCatching {
                val tmp = File(context.filesDir, "$FILE_NAME.tmp")
                val bundle = SavedAirframeBundle(
                    version = 1,
                    cadLabState = cad,
                    testedAirframe = tested
                )
                OutputStreamWriter(GZIPOutputStream(FileOutputStream(tmp)), Charsets.UTF_8).use { writer ->
                    gson.toJson(bundle, writer)
                }
                if (outFile.exists()) outFile.delete()
                if (!tmp.renameTo(outFile)) {
                    tmp.copyTo(outFile, overwrite = true)
                    tmp.delete()
                }
                true
            }.getOrDefault(false)
        }
    }

    fun load(context: Context): SavedAirframeBundle? {
        synchronized(lock) {
            val inFile = targetFile(context)
            if (!inFile.exists() || inFile.length() <= 0L) return null
            return runCatching {
                InputStreamReader(GZIPInputStream(FileInputStream(inFile)), Charsets.UTF_8).use { reader ->
                    val parsed = gson.fromJson(reader, SavedAirframeBundle::class.java)
                    if (parsed != null && parsed.cadLabState != null) parsed else null
                }
            }.getOrNull()
        }
    }

    fun clear(context: Context) {
        synchronized(lock) {
            val f = targetFile(context)
            if (f.exists()) f.delete()
        }
    }
}
