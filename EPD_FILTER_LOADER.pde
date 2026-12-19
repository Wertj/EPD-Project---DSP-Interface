import processing.serial.*;

Serial myPort;  

void setup() {
  size(500, 500);
  // List all available serial ports in the console to find the correct index
  printArray(Serial.list());
  String portName = Serial.list()[4]; 
  myPort = new Serial(this, portName, 9600);
  // Load the file from the data folder into an array
  String[] lines = loadStrings("FilterProfile.txt");
  for (int i = 0 ; i < lines.length; i++) {
    println(lines[i]);
    myPort.write(lines[i]);
  }
}
