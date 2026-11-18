package frc.robot.subsystems;

import com.ctre.phoenix6.Orchestra;
import com.ctre.phoenix6.hardware.TalonFX;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.Command;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

@LoggedObject
public class Music extends SubsystemBase {

    private ArrayList<String> songList = new ArrayList<>();
    private int number = 0;
    @Log
    private String selectedSong;
    private final List<Orchestra> orchestras = new ArrayList<>();
    private final Orchestra complexOrchestra = new Orchestra();
    public Music() {
        // Initialize orchestras, add one for each motor

        String[] songs = { "mario_theme", "imperial_march", "megalovania2", "national_anthem", "pirate",
                "rickroll", "jingle_bells" };

        for (String song : songs) {
            songList.add("music/" + song + ".chrp");
        }

        songList.add("music/mario_theme.chrp");

    }

    public void addInstrument(TalonFX motor) {
        Orchestra orchestra = new Orchestra();
        orchestra.addInstrument(motor);
        orchestras.add(orchestra);
        

        complexOrchestra.addInstrument(motor);
        

    }

    // public Command complexOrchestraTestCommand() {
    //     return runOnce(() -> {
    //         System.out.println("Playing complexOrchestraTest");
    //         complexOrchestra.loadMusic("all_i_want_for_christmas.chrp");
    //         complexOrchestra.play();
    //     }).ignoringDisable(true);
    // }
        public Command complexOrchestraTestCommand() {
        return runOnce(() -> {
            System.out.println("Playing complex orchestra");
            Path songPath = Filesystem.getDeployDirectory().toPath()
                    .resolve("music")
                    .resolve("all_i_want_for_christmas.chrp");

            complexOrchestra.loadMusic(songPath.toString());
            complexOrchestra.play();
        }).ignoringDisable(true);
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
