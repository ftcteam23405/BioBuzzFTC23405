package org.firstinspires.ftc.teamcode.commandbase.util;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.io.FileWriter;

public class SavedAngleTest {
    @Rule
    public TemporaryFolder folder = new TemporaryFolder();

    private static double waitFor(SavedAngle angle, double expected) throws Exception {
        for (int i = 0; i < 200 && angle.read() != expected; i++) Thread.sleep(10);
        return angle.read();
    }

    @Test
    public void isThereAfterARestart() throws Exception {
        File file = new File(folder.getRoot(), "angle.txt");
        new SavedAngle(file).update(-119.5, 0);
        assertEquals(-119.5, waitFor(new SavedAngle(file), -119.5), 0);
    }

    @Test
    public void keepsUpWithTheTurret() throws Exception {
        SavedAngle angle = new SavedAngle(new File(folder.getRoot(), "angle.txt"));
        angle.update(10, 0);
        assertEquals(10, waitFor(angle, 10), 0);
        Thread.sleep(50); // let the first write finish
        angle.update(40, 600_000_000L);
        assertEquals(40, waitFor(angle, 40), 0);
    }

    @Test
    public void missingOrBrokenFileIsNaN() throws Exception {
        File file = new File(folder.getRoot(), "angle.txt");
        assertTrue(Double.isNaN(new SavedAngle(file).read()));
        try (FileWriter writer = new FileWriter(file)) {
            writer.write("abc");
        }
        assertTrue(Double.isNaN(new SavedAngle(file).read()));
    }
}
