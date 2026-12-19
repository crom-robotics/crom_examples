--  Copyright 2026 Intelligent Robotics Lab
--
--  Licensed under the Apache License, Version 2.0 (the "License");
--  you may not use this file except in compliance with the License.
--  You may obtain a copy of the License at
--
--      http://www.apache.org/licenses/LICENSE-2.0
--
--  Unless required by applicable law or agreed to in writing, software
--  distributed under the License is distributed on an "AS IS" BASIS,
--  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
--  See the License for the specific language governing permissions and
--  limitations under the License.

--  A component with parameters: `ros2 run crom_examples cruise_ada`.
--
--  Twice per second it says how fast it is going, on the console and on /cruise. How fast is
--  a parameter, max_speed, declared with its limits: between 0 and 2 m/s. It can be given
--  when the component starts and changed while it runs:
--
--      ros2 run crom_examples cruise_ada --ros-args -p max_speed:=0.5
--      ros2 param set /cruise max_speed 1.5
--
--  There is no callback: the step reads the parameter like it reads an input, a change is
--  applied between two steps, and one that breaks what was declared (max_speed 9) is refused
--  before it reaches the component.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Long_Float_Text_IO;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Interfaces;
with Crom;
with Crom.Parameters;
with Crom.Topics;
with Example_Interfaces.String_Msg;

procedure Cruise is

   use Ada.Strings.Unbounded;
   use Crom.Parameters;

   package Strings is new Crom.Topics
     (Example_Interfaces.String_Msg.Message, Example_Interfaces.String_Msg.Type_Name,
      Example_Interfaces.String_Msg.Encode, Example_Interfaces.String_Msg.Decode);

   --  A number as the other languages print it: 2, 0.5, 1.25.
   function Number (Value : Long_Float) return String is
      Text : String (1 .. 40);
      Last : Natural;
   begin
      Ada.Long_Float_Text_IO.Put (Text, Value, Aft => 6, Exp => 0);
      Last := Text'Last;
      while Text (Last) = '0' loop
         Last := Last - 1;
      end loop;
      if Text (Last) = '.' then
         Last := Last - 1;
      end if;
      return Ada.Strings.Fixed.Trim (Text (1 .. Last), Ada.Strings.Left);
   end Number;

   function Image (N : Interfaces.Integer_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Integer_64'Image (N), Ada.Strings.Left));

   Component : Crom.Component;
   Max_Speed : Param;
   Label     : Param;
   Wheels    : Param;
   Out_Topic : Strings.Output;

   procedure Step (Cycle : in out Crom.Cycle) is
      Message : Example_Interfaces.String_Msg.Message;
   begin
      if Updated (Max_Speed) then
         Crom.Log_Info (Component, "max_speed is now " & Number (Get_Float (Max_Speed)) & " m/s");
      end if;
      --  The same value from the start of the step to its end, whatever is asked meanwhile.
      Message.data := To_Unbounded_String (Get_String (Label) & " at " & Number (Get_Float (Max_Speed)) & " m/s");
      Ada.Text_IO.Put_Line
        ("Cycle " & Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (Crom.Number (Cycle)), Ada.Strings.Left)
         & ": " & To_String (Message.data));
      Ada.Text_IO.Flush;
      Strings.Set (Out_Topic, Message);
   end Step;

   procedure Run is new Crom.Run_Alone (Step);

   Report : Crom.Run_Report;

begin
   Crom.Init;
   Crom.Create (Component, "cruise");
   Create
     (Max_Speed, Component, "max_speed", 1.0,
      (Description => To_Unbounded_String ("How fast to go, in m/s"), Has_Range => True, Min => 0.0, Max => 2.0,
       others => <>));
   Create (Label, Component, "label", "Cruising");
   --  Said once, when it starts: nobody changes it afterwards.
   Create (Wheels, Component, "wheels", Interfaces.Integer_64'(4), (Read_Only => True, others => <>));
   Strings.Connect (Out_Topic, Component, "/cruise");
   Crom.Log_Info
     (Component, Image (Get_Integer (Wheels)) & " wheels, at most " & Number (Get_Float (Max_Speed)) & " m/s");
   Run (Component, Crom.Hz (2.0), Report);
   Ada.Text_IO.Put_Line
     ("Stopped: " & Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (Report.Steps), Ada.Strings.Left)
      & " steps");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "cruise: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Cruise;
