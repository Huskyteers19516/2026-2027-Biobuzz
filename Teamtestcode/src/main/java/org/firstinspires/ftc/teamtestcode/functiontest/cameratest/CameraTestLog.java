package org.firstinspires.ftc.teamtestcode.functiontest.cameratest;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

public final class CameraTestLog {

    public static final File FOLDER = new File(AppUtil.FIRST_FOLDER, "cameratest");

    private final File file;
    private final String header;
    private boolean headerWritten = false;
    private int rows = 0;
    private String lastError = "";

    public CameraTestLog(String name, String header) {
        String stamp = new SimpleDateFormat("MMdd-HHmmss", Locale.US).format(new Date());
        this.file = new File(FOLDER, name + "-" + stamp + ".csv");
        this.header = header;
    }

    public synchronized void row(Object... values) {
        StringBuilder line = new StringBuilder();
        for (int i = 0; i < values.length; i++) {
            if (i > 0) {
                line.append(',');
            }
            Object v = values[i];
            if (v instanceof Double) {
                double d = (Double) v;
                line.append(Double.isNaN(d) ? "" : String.format(Locale.US, "%.3f", d));
            } else {
                line.append(v == null ? "" : String.valueOf(v).replace(',', ';'));
            }
        }
        try {
            if (!FOLDER.exists() && !FOLDER.mkdirs()) {
                lastError = "cannot create " + FOLDER;
                return;
            }
            try (Writer writer = new OutputStreamWriter(new FileOutputStream(file, true), StandardCharsets.UTF_8)) {
                if (!headerWritten) {
                    writer.write(header);
                    writer.write('\n');
                    headerWritten = true;
                }
                writer.write(line.toString());
                writer.write('\n');
            }
            rows++;
            lastError = "";
        } catch (IOException | RuntimeException e) {
            lastError = e.getClass().getSimpleName() + ": " + e.getMessage();
        }
    }

    public synchronized int rows() {
        return rows;
    }

    public synchronized String status() {
        if (!lastError.isEmpty()) {
            return "!! LOG FAILED " + lastError;
        }
        return rows == 0 ? "nothing saved yet -> " + file.getName() : rows + " rows -> " + file.getPath();
    }
}
