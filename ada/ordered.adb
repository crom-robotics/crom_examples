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

--  One stage of a pipeline ordered by the system file:
--  `ros2 run crom_examples ordered_ada camera|smoother|pilot [cycles]`.
--
--  The camera stamps a reading, the smoother passes it on and the pilot says how old it is.
--  Each is a plain component in a process of its own, at 10 Hz. Run alone, they wake when
--  they happen to: the pilot works on readings of any age up to two periods. With the order
--  of `ordered.system.yaml` in the domain (`crom schedule set ordered.system.yaml`), each
--  runs in its place of the period of the machine, and the pilot works on the reading of
--  that same period, always as old as the deadlines before it (40 ms here). No code changes.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Topics;
with Example_Interfaces.String_Msg;
with Interfaces;

procedure Ordered is

   use Ada.Strings.Unbounded;
   use type Interfaces.Integer_64;

   package Strings is new Crom.Topics
     (Example_Interfaces.String_Msg.Message, Example_Interfaces.String_Msg.Type_Name,
      Example_Interfaces.String_Msg.Encode, Example_Interfaces.String_Msg.Decode);

   function Image (Value : Interfaces.Integer_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Integer_64'Image (Value), Ada.Strings.Left));

   function Image (Value : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (Value), Ada.Strings.Left));

   procedure Say (Line : String) is
   begin
      Ada.Text_IO.Put_Line (Line);
      Ada.Text_IO.Flush;
   end Say;

   Component : Crom.Component;
   Raw_In    : Strings.Input;
   Raw_Out   : Strings.Output;
   Smooth_In : Strings.Input;
   Smooth    : Strings.Output;
   Inputs    : Crom.Input_Set;
   Report    : Crom.Run_Report;
   --  Each stage may take 20 ms: what the order adds up to place them.
   Schedule  : Crom.Schedule := Crom.Hz (10.0);
   --  In real time, what it writes has room for it from the start: 64 bytes.
   Room      : Crom.Options := Crom.Default_Options;

   --  A reading is the instant it was taken.
   procedure Take (Cycle : in out Crom.Cycle) is
   begin
      Strings.Set (Raw_Out, (data => To_Unbounded_String (Image (Crom.Nanoseconds (Cycle.Now)))));
   end Take;

   procedure Pass_On (Cycle : in out Crom.Cycle) is
      pragma Unreferenced (Cycle);
      Reading : Example_Interfaces.String_Msg.Message;
      Found   : Boolean;
   begin
      Strings.Get (Raw_In, Reading, Found);
      if Found then
         Strings.Set (Smooth, Reading);
      end if;
   end Pass_On;

   procedure Drive (Cycle : in out Crom.Cycle) is
      Reading : Example_Interfaces.String_Msg.Message;
      Found   : Boolean;
   begin
      Strings.Get (Smooth_In, Reading, Found);
      if Found then
         Say
           ("Cycle " & Image (Cycle.Number) & ": the pilot works on a reading "
            & Image ((Crom.Nanoseconds (Cycle.Now) - Interfaces.Integer_64'Value (To_String (Reading.data)))
                     / 1_000_000)
            & " ms old");
      end if;
   end Drive;

   procedure Run_Camera is new Crom.Run_Alone (Take);
   procedure Run_Smoother is new Crom.Run (Pass_On);
   procedure Run_Pilot is new Crom.Run (Drive);

   Role : constant String :=
     (if Ada.Command_Line.Argument_Count >= 1 then Ada.Command_Line.Argument (1) else "");

begin
   Crom.Init;
   Schedule.Deadline := 0.02;
   --  Its step takes at most 5 ms: in real time on processor 0, crom check proves it fits.
   Schedule.Budget := 0.005;
   Schedule.Realtime := Crom.If_Permitted;
   Schedule.Cpu := 0;
   Room.Capacity := 64;
   if Ada.Command_Line.Argument_Count >= 2 then
      Schedule.Max_Cycles := Natural'Value (Ada.Command_Line.Argument (2));
   end if;
   if Role = "camera" then
      Crom.Create (Component, "camera");
      Strings.Connect (Raw_Out, Component, "/raw", Room);
      Run_Camera (Component, Schedule, Report);
   elsif Role = "smoother" then
      Crom.Create (Component, "smoother");
      Strings.Connect (Raw_In, Component, "/raw");
      Strings.Connect (Smooth, Component, "/smooth", Room);
      Crom.Watch (Inputs, Raw_In);
      Run_Smoother (Component, Schedule, Inputs, Report);
   elsif Role = "pilot" then
      Crom.Create (Component, "pilot");
      Strings.Connect (Smooth_In, Component, "/smooth");
      Crom.Watch (Inputs, Smooth_In);
      Run_Pilot (Component, Schedule, Inputs, Report);
   else
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "usage: ordered_ada camera|smoother|pilot [cycles]");
      Ada.Command_Line.Set_Exit_Status (2);
   end if;
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "ordered: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Ordered;
