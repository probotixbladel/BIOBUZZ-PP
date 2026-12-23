package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

public class DataLogger {

	private BufferedWriter writer;
	private final ElapsedTime timer = new ElapsedTime();
	private final Map<String, Object> values = new LinkedHashMap<>();
	private File file;
	private boolean firstEntry = true;

	public DataLogger(String fileName) {
		try {
			file = getUniqueFile(fileName);
			writer = new BufferedWriter(new FileWriter(file, false));
			writer.write("[\n");
			timer.reset();
		} catch (IOException e) {
			writer = null;
		}
	}

	public void put(String label, Object value) {
		values.put(label, value);
	}

	public void write() {
		if (writer == null) return;

		StringBuilder sb = new StringBuilder();
		sb.append("{\"time\": ").append(String.format(Locale.US, "%.3f", timer.seconds()));
		for (Map.Entry<String, Object> entry : values.entrySet()) {
			sb.append(", \"").append(escape(entry.getKey())).append("\": ")
					.append(toJson(entry.getValue()));
		}
		sb.append("}");
		values.clear();

		try {
			if (!firstEntry) writer.write(",\n");
			writer.write("  " + sb);
			firstEntry = false;
		} catch (IOException ignored) {}
	}

	public void flush() {
		if (writer == null) return;
		try {
			writer.flush();
		} catch (IOException ignored) {}
	}

	public void close() {
		if (writer == null) return;
		try {
			writer.write("\n]\n");
			writer.close();
		} catch (IOException ignored) {}
		writer = null;
	}

	public File getFile() {
		return file;
	}

	private String toJson(Object value) {
		if (value == null) return "null";
		if (value instanceof Double || value instanceof Float) {
			double d = ((Number) value).doubleValue();
			if (Double.isNaN(d) || Double.isInfinite(d)) return "null"; // not valid JSON
			return String.format(Locale.US, "%s", value);
		}
		if (value instanceof Number || value instanceof Boolean) {
			return value.toString();
		}
		return "\"" + escape(value.toString()) + "\"";
	}

	private String escape(String s) {
		return s.replace("\\", "\\\\")
				.replace("\"", "\\\"")
				.replace("\n", "\\n")
				.replace("\r", "\\r")
				.replace("\t", "\\t");
	}


	private File getUniqueFile(String fileName) {
		File dir = new File(AppUtil.FIRST_FOLDER, "java/src/Datalogs");
		dir.mkdirs(); // create the folder if it doesn't exist

		int dot = fileName.lastIndexOf('.');
		String base = (dot == -1) ? fileName : fileName.substring(0, dot);
		String ext  = (dot == -1) ? ""       : fileName.substring(dot);

		File f = new File(dir, fileName);
		for (int i = 1; f.exists(); i++) {
			f = new File(dir, base + "_" + i + ext);
		}
		return f;
	}
}