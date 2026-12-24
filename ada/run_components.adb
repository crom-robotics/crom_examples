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
--  Several components in one process, run together: `ros2 run crom_examples run_components_ada`.
--
--  A camera grabs ten images per second and a detector looks at each one as it comes: two
--  components, each with its activity, given to one Run. Each keeps its own life cycle
--  (`crom lifecycle set /detector deactivate` stops only the detector), and the run ends
--  when one of them ends.
--
--      run_components_ada        until Ctrl-C
--      run_components_ada 20     stop after 20 images

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Activities;
with Example_Interfaces.String_Msg;
with Example_Interfaces.String_Msg.Topics;

procedure Run_Components is

   use Ada.Strings.Unbounded;

   package Strings renames Example_Interfaces.String_Msg.Topics;

   function Image (N : Long_Long_Integer) return String is
     (Ada.Strings.Fixed.Trim (Long_Long_Integer'Image (N), Ada.Strings.Left));

   procedure Print (Message : Example_Interfaces.String_Msg.Message; Info : Crom.Sample_Info) is
      pragma Unreferenced (Info);
   begin
      Ada.Text_IO.Put_Line ("Detector: looked at " & To_String (Message.data));
      Ada.Text_IO.Flush;
   end Print;

   procedure Drain is new Strings.Drain (Print);

   package Parts is

      type Camera;
      type Grab_Step (Node : not null access Camera) is new Crom.Activities.Step_Handler with null record;
      overriding procedure On_Step (H : in out Grab_Step; C : in out Crom.Cycle);

      type Camera is new Crom.Component with record
         Images   : Strings.Output;
         Grabbing : aliased Grab_Step (Camera'Access);
         Grab     : Crom.Activities.Activity;
      end record;

      procedure Create (Node : in out Camera; Images : Natural);

      type Detector;
      type Detect_Step (Node : not null access Detector) is new Crom.Activities.Step_Handler with null record;
      overriding procedure On_Step (H : in out Detect_Step; C : in out Crom.Cycle);

      type Detector is new Crom.Component with record
         Images    : Strings.Input;
         Detecting : aliased Detect_Step (Detector'Access);
         Detect    : Crom.Activities.Activity;
      end record;

      procedure Create (Node : in out Detector);

   end Parts;

   package body Parts is

      procedure Create (Node : in out Camera; Images : Natural) is
         Ports    : Crom.Activities.Port_Set;
         Schedule : Crom.Schedule := Crom.Hz (10.0);
      begin
         Node.Create ("camera");
         Strings.Connect (Node.Images, Node, "/images");
         Crom.Activities.Own (Ports, Node.Images);
         Schedule.Max_Cycles := Images;
         Node.Grab.Create (Node, "grab", Schedule, Ports, Node.Grabbing'Access);
      end Create;

      overriding procedure On_Step (H : in out Grab_Step; C : in out Crom.Cycle) is
         Message : Example_Interfaces.String_Msg.Message;
      begin
         Message.data := To_Unbounded_String ("image " & Image (Long_Long_Integer (Crom.Number (C))));
         Strings.Set (H.Node.Images, Message);
      end On_Step;

      procedure Create (Node : in out Detector) is
         Inputs : Crom.Activities.Port_Set;
      begin
         Node.Create ("detector");
         Strings.Connect (Node.Images, Node, "/images");
         Crom.Activities.Own (Inputs, Node.Images);
         --  No clock: it runs when an image comes.
         Node.Detect.Create (Node, "detect", Crom.On_New_Data, Inputs, Node.Detecting'Access);
      end Create;

      overriding procedure On_Step (H : in out Detect_Step; C : in out Crom.Cycle) is
         pragma Unreferenced (C);
         Count : Natural;
      begin
         Drain (H.Node.Images, Count);
      end On_Step;

   end Parts;

   Images   : Natural := 0;
   Camera   : aliased Parts.Camera;
   Detector : aliased Parts.Detector;
   Reports  : Crom.Activities.Report_List (1 .. 2);
begin
   Crom.Init;
   if Ada.Command_Line.Argument_Count > 0 then
      Images := Natural'Value (Ada.Command_Line.Argument (1));
   end if;
   Parts.Create (Camera, Images);
   Parts.Create (Detector);
   Crom.Activities.Run
     (Crom.Activities.Component_List'(Camera'Unchecked_Access, Detector'Unchecked_Access),
      Crom.Activities.No_Sequences, Reports);
   Ada.Text_IO.Put_Line
     ("Stopped: " & Image (Long_Long_Integer (Reports (1).Steps)) & " images, "
      & Image (Long_Long_Integer (Reports (2).Steps)) & " looks");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "run_components: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Run_Components;
