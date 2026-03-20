package frc.robot.subsystems;

import com.ctre.phoenix6.Orchestra;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.Command;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.util.ArrayList;
import java.util.List;

public class Music extends SubsystemBase {

    private ArrayList<String> songList = new ArrayList<>();
    private int number = 0;

    private final List<Orchestra> orchestras = new ArrayList<>();

    public Music() {
        // Initialize orchestras
        for (int i = 0; i <= 8; i++) {
            orchestras.add(new Orchestra());
        }

        // Add songs
        songList.add("music/pirate.chrp");
        songList.add("music/mario_theme.chrp");
        songList.add("music/megalovania.chrp");
        songList.add("music/chill_music.chrp");
        songList.add("music/star_wars_2.chrp");
        songList.add("music/star_wars_1.chrp");
        songList.add("music/rickroll.chrp");
        songList.add("music/imperial_march.chrp");
        songList.add("music/megalovania2.chrp");
        songList.add("music/national_anthem.chrp");

    }

    public void addInstrument(TalonFX motor, int orchestraIndex) {
        if (orchestraIndex < 0 || orchestraIndex >= orchestras.size()) {
            throw new IllegalArgumentException("Invalid orchestra index: " + orchestraIndex);
        }
        orchestras.get(orchestraIndex).addInstrument(motor);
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

            String song = songList.get(number);

            // Load the song in all orchestras
            for (Orchestra o : orchestras) {
                o.loadMusic(song);
            }

            System.out.println("Song " + number);
            System.out.println("Selected song is " + song);
        }).ignoringDisable(true);
    }

    public Command playCommand() {
        return runOnce(() -> {
            System.out.println("Playing " + songList.get(number));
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
