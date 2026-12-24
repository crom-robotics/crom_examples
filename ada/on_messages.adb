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


--  Code that runs when a message comes on either of two topics: `ros2 run crom_examples on_messages_ada`.
--
--  Like two callbacks of ROS 2, but one step of CROM: it runs as soon as /left or /right has
--  new data, and sees what came on each since its last run. The two never run at the same
--  time, so what they share needs no lock.
--
--      on_messages_ada        until Ctrl-C
--      on_messages_ada 4      stop after 4 runs

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Activities;
with Example_Interfaces.String_Msg;
with Example_Interfaces.String_Msg.Topics;

procedure On_Messages is

   package Strings renames Example_Interfaces.String_Msg.Topics;

   --  How many messages it heard: only its step touches it.
   Count_So_Far : Natural := 0;

   procedure Heard (Topic : String; Message : Example_Interfaces.String_Msg.Message) is
   begin
      Count_So_Far := Count_So_Far + 1;
      Ada.Text_IO.Put_Line
        ("I heard on " & Topic & ": [" & Ada.Strings.Unbounded.To_String (Message.data) & "] ("
         & Ada.Strings.Fixed.Trim (Natural'Image (Count_So_Far), Ada.Strings.Left) & " so far)");
      Ada.Text_IO.Flush;
   end Heard;

   procedure Print_1 (Message : Example_Interfaces.String_Msg.Message; Info : Crom.Sample_Info) is
      pragma Unreferenced (Info);
   begin
      Heard ("/left", Message);
   end Print_1;

   procedure Print_2 (Message : Example_Interfaces.String_Msg.Message; Info : Crom.Sample_Info) is
      pragma Unreferenced (Info);
   begin
      Heard ("/right", Message);
   end Print_2;

   procedure Drain_1 is new Strings.Drain (Print_1);
   procedure Drain_2 is new Strings.Drain (Print_2);

   package Listeners is

      type Listener;

      type Listen_Step (Node : not null access Listener) is new Crom.Activities.Step_Handler with null record;
      overriding procedure On_Step (H : in out Listen_Step; C : in out Crom.Cycle);

      type Listener is new Crom.Component with record
         Left, Right : Strings.Input;
         Listening            : aliased Listen_Step (Listener'Access);
         Listen               : Crom.Activities.Activity;
      end record;

      procedure Create (Node : in out Listener; Runs : Natural);

   end Listeners;

   package body Listeners is

      procedure Create (Node : in out Listener; Runs : Natural) is
         Inputs   : Crom.Activities.Port_Set;
         Schedule : Crom.Schedule := Crom.On_New_Data;
      begin
         Node.Create ("on_messages");
         Strings.Connect (Node.Left, Node, "/left");
         Strings.Connect (Node.Right, Node, "/right");
         Crom.Activities.Own (Inputs, Node.Left);
         Crom.Activities.Own (Inputs, Node.Right);
         Schedule.Max_Cycles := Runs;
         Node.Listen.Create (Node, "listen", Schedule, Inputs, Node.Listening'Access);
      end Create;

      --  Only the one that has news gives something.
      overriding procedure On_Step (H : in out Listen_Step; C : in out Crom.Cycle) is
         pragma Unreferenced (C);
         Count : Natural;
      begin
         Drain_1 (H.Node.Left, Count);
         Drain_2 (H.Node.Right, Count);
      end On_Step;

   end Listeners;

   Node    : Listeners.Listener;
   Runs    : Natural := 0;
   Reports : Crom.Activities.Report_List (1 .. 1);
begin
   Crom.Init;
   if Ada.Command_Line.Argument_Count > 0 then
      begin
         Runs := Natural'Value (Ada.Command_Line.Argument (1));
      exception
         when Constraint_Error => null;
      end;
   end if;
   Listeners.Create (Node, Runs);
   Crom.Activities.Run (Node, Reports);
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "on_messages: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end On_Messages;
