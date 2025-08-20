package frc.lib.structure.mechanisms;

import com.google.gson.Gson;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Loads SetpointGroup from a JSON file. JSON format: { "timeline": [ { "t": 0.0, "setpoints": {
 * "Arm": {"pos": 0.0, "vel": 0.0, "acc": 0.0}, "Elev": { ... } } }, { "t": 0.02, "setpoints": { ...
 * } } ] }
 */
public class SetpointGroupJsonLoader {
  private static final Gson GSON = new Gson();

  /**
   * Load SetpointGroup from a File object.
   */
  public SetpointGroup load(File file) throws IOException {
    try (FileReader reader = new FileReader(file)) {
      JsonObject root = JsonParser.parseReader(reader).getAsJsonObject();
      JsonArray timeline = root.getAsJsonArray("timeline");
      List<Double> times = new ArrayList<>();
      List<Map<String, SetPoint>> all = new ArrayList<>();

      for (JsonElement e : timeline) {
        JsonObject entry = e.getAsJsonObject();
        double t = entry.get("t").getAsDouble();
        JsonObject sps = entry.getAsJsonObject("setpoints");

        Map<String, SetPoint> map = new LinkedHashMap<>();
        for (Map.Entry<String, JsonElement> me : sps.entrySet()) {
          String name = me.getKey();
          JsonObject sp = me.getValue().getAsJsonObject();
          double pos = sp.get("pos").getAsDouble();
          double vel = sp.get("vel").getAsDouble();
          double acc = sp.get("acc").getAsDouble();
          // Optional feedforward axis value from JSON
          double ff = Double.NaN;
          if (sp.has("ff")) {
            JsonElement ffe = sp.get("ff");
            if (ffe.isJsonPrimitive() && ffe.getAsJsonPrimitive().isNumber()) {
              ff = ffe.getAsDouble();
            } else if (ffe.isJsonObject()) {
              JsonObject ffo = ffe.getAsJsonObject();
              if (ffo.has("total") && ffo.get("total").isJsonPrimitive()) {
                ff = ffo.get("total").getAsDouble();
              } else if (ffo.has("axis") && ffo.get("axis").isJsonPrimitive()) {
                ff = ffo.get("axis").getAsDouble();
              } else if (ffo.has("components") && ffo.get("components").isJsonObject()) {
                JsonObject comp = ffo.getAsJsonObject("components");
                double sum = 0.0;
                if (comp.has("gravity")) sum += comp.get("gravity").getAsDouble();
                if (comp.has("inertia")) sum += comp.get("inertia").getAsDouble();
                if (comp.has("gyro")) sum += comp.get("gyro").getAsDouble();
                if (comp.has("friction")) sum += comp.get("friction").getAsDouble();
                ff = sum;
              }
            }
          } else if (sp.has("ffAxis")) {
            ff = sp.get("ffAxis").getAsDouble();
          } else if (sp.has("ffTotal")) {
            ff = sp.get("ffTotal").getAsDouble();
          }
          map.put(name, new SetPoint(pos, vel, acc, ff));
        }
        times.add(t);
        all.add(map);
      }

      return new SetpointGroup(times, all);
    }
  }

  /**
   * Load SetpointGroup from a string path or filename.
   * If the string doesn't contain a path separator, it's treated as a filename in the deploy directory.
   * 
   * @param pathOrFilename The file path or filename
   * @return SetpointGroup loaded from the file
   * @throws IOException if the file cannot be read
   */
  public SetpointGroup load(String pathOrFilename) throws IOException {
    File file;
    
    // Check if the string contains a path separator (indicating it's a full path)
    if (pathOrFilename.contains(File.separator) || pathOrFilename.contains("/") || pathOrFilename.contains("\\")) {
      // It's a full path
      file = new File(pathOrFilename);
    } else {
      // It's just a filename, assume it's in the deploy directory
      // Note: This requires edu.wpi.first.wpilibj.Filesystem, but we can't import it here
      // So we'll use a relative path approach
      file = new File("src/main/deploy/" + pathOrFilename);
      
      // If that doesn't exist, try without .json extension
      if (!file.exists() && !pathOrFilename.endsWith(".json")) {
        file = new File("src/main/deploy/" + pathOrFilename + ".json");
      }
    }
    
    return load(file);
  }
}
