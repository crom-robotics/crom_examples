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


--  The ROS 2 demo listener, as a type derived from Crom.Component: `ros2 run crom_examples listener_class_ada`.
--
--  Reads example_interfaces/msg/String from /chatter, whoever writes it: another CROM
--  component through shared memory, or a ROS 2 node through cromd. No loop of its own:
--  CROM runs its step at 10 Hz, and each step handles what arrived since the last one.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Crom.Activities;
with Example_Interfaces.String_Msg;
with Example_Interfaces.String_Msg.Topics;

procedure Listener_Class is

   package Strings renames Example_Interfaces.String_Msg.Topics;

   procedure Print (Message : Example_Interfaces.String_Msg.Message; Info : Crom.Sample_Info) is
      pragma Unreferenced (Info);
   begin
      Ada.Text_IO.Put_Line ("I heard: [" & Ada.Strings.Unbounded.To_String (Message.data) & "]");
      Ada.Text_IO.Flush;
   end Print;

   procedure Drain is new Strings.Drain (Print);

   package Listeners is

      type Listener;

      type Listen_Step (Node : not null access Listener) is new Crom.Activities.Step_Handler with null record;
      overriding procedure On_Step (H : in out Listen_Step; C : in out Crom.Cycle);

      type Listener is new Crom.Component with record
         Chatter   : Strings.Input;
         Listening : aliased Listen_Step (Listener'Access);
         Listen    : Crom.Activities.Activity;
      end record;

      procedure Create (Node : in out Listener);

   end Listeners;

   package body Listeners is

      procedure Create (Node : in out Listener) is
         Inputs : Crom.Activities.Port_Set;
      begin
         Node.Create ("listener");
         Strings.Connect (Node.Chatter, Node, "/chatter");
         --  Its inputs: what each cycle takes a picture of when it begins.
         Crom.Activities.Own (Inputs, Node.Chatter);
         Node.Listen.Create (Node, "listen", Crom.Hz (10.0), Inputs, Node.Listening'Access);
      end Create;

      --  Every message that came since the last cycle, from every writer.
      overriding procedure On_Step (H : in out Listen_Step; C : in out Crom.Cycle) is
         pragma Unreferenced (C);
         Count : Natural;
      begin
         Drain (H.Node.Chatter, Count);
      end On_Step;

   end Listeners;

   Node    : Listeners.Listener;
   Reports : Crom.Activities.Report_List (1 .. 1);
begin
   Crom.Init;
   Listeners.Create (Node);
   --  Until Ctrl-C.
   Crom.Activities.Run (Node, Reports);
exception
   when Error : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "listener_class: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Listener_Class;
