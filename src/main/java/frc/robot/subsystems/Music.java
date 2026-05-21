package frc.robot.subsystems;

import com.ctre.phoenix6.Orchestra;
import com.ctre.phoenix6.hardware.TalonFX;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.wpilibj2.command.Command;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.io.File;
import java.util.ArrayList;
import java.util.List;

@LoggedObject
public class Music extends SubsystemBase {

    private ArrayList<String> songList = new ArrayList<>();
    private int number = 0;
    private String selectedSong;
    private final List<Orchestra> orchestras = new ArrayList<>();

    public Music() {
        // Initialize orchestras, add one for each motor

        File musicFolder = new File("music");

        // Go through the folder music, the default for this stuff in within the deploy
        // folder so it goes from deploy folder to music folder and then goes through
        // everything and adds all the songs to the list
        for (File file : musicFolder.listFiles()) {
            if (file.isFile()) {
                songList.add(file.getPath());
            }
        }

    }

    public void addInstrument(TalonFX motor) {
        Orchestra orchestra = new Orchestra();
        orchestra.addInstrument(motor);
        orchestras.add(orchestra);
    }

    /**
     * Changes the selected song incrementing the list by x
     * 
     * @param increment number to increment should be -1 or 1
     * @return the command
     */
    public Command incrementSongCommand(int increment) {
        return runOnce(() -> {
            number += increment;
            number = Math.max(0, Math.min(number, songList.size() - 1));

            selectedSong = songList.get(number);

            // Load the song in all orchestras
            for (Orchestra o : orchestras) {
                o.loadMusic(selectedSong);
            }

            System.out.println("Song " + number);
            System.out.println("Selected song is " + selectedSong);
        }).ignoringDisable(true);
    }

    public Command playCommand() {
        return runOnce(() -> {
            System.out.println("Playing " + selectedSong);
            for (Orchestra o : orchestras) {
                o.play();
            }
        }).ignoringDisable(true);
    }

    public Command stopCommand() {
        return runOnce(() -> {
            System.out.println("Stopping all orchestras");
            for (Orchestra o : orchestras) {
                o.stop();
            }
        }).ignoringDisable(true);
    }

    public Command pauseCommand() {
        return runOnce(() -> {
            System.out.println("Pausing all orchestras");
            for (Orchestra o : orchestras) {
                o.pause();
            }
        }).ignoringDisable(true);
    }

}
