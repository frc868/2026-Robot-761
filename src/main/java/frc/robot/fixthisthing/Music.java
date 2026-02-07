package frc.robot.subsystems;

import com.ctre.phoenix6.Orchestra;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.Command;


import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.util.ArrayList;

public class Music extends SubsystemBase{

    private ArrayList<String> songList = new ArrayList<>();
    private int number = 0;   
        
    private final Orchestra orchestra = new Orchestra();

    public Music() {
        songList.add("music/pirate.chrp");
        songList.add("music/mario_theme.chrp");
        songList.add("music/megalovania.chrp");
        songList.add("music/mario_theme.chrp");
        songList.add("music/chill_music.chrp");
        songList.add("music/star_wars_2.chrp");
        songList.add("music/star_wars_1.chrp");
        songList.add("music/rickroll.chrp");
        songList.add("music/rickroll2.chrp");
        songList.add("music/rickroll3.chrp");
        songList.add("music/rickroll4.chrp");


    }

    public void addInstrument(TalonFX motor) {
        orchestra.addInstrument(motor);
    }

    /**
     *Changes the selected song incrementing the list by x
    * @param increment number to increment should be -1 or 1
    * @return the command
    */
    public Command incrementSongCommand(int increment) {
        return runOnce(() -> {
            number += increment;
            number = Math.max(0, Math.min(number, songList.size() - 1));
            orchestra.loadMusic(songList.get(number));
            System.out.println("Song " + number);
            System.out.println("Selected song is " + songList.get(number));
        });
    }

    public Command playCommand() {
        return runOnce(() -> {
            System.out.println("Playing " + songList.get(number));
            orchestra.play();
        });
    }

    //Below command are redundant but nice to have
    public Command stopCommand() {
        System.out.println("stopping");
        return runOnce(() -> orchestra.stop());
    }
    
    public Command pauseCommand() {
        System.out.println("paused");
        return runOnce(() -> orchestra.pause());
    }

}
