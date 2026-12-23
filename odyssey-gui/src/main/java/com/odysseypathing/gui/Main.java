package com.odysseypathing.gui;

import static com.odysseypathing.gui.FieldCoordinates.fieldX_MM_TO_PX;
import static com.odysseypathing.gui.FieldCoordinates.fieldX_PX_TO_MM;
import static com.odysseypathing.gui.FieldCoordinates.fieldY_MM_TO_PX;
import static com.odysseypathing.gui.FieldCoordinates.fieldY_PX_TO_MM;

import com.odysseypathing.geometry.Vector2d;
import com.odysseypathing.path.BezierCurve;
import com.odysseypathing.path.heading.ConstantInterpolator;

import javafx.application.Application;
import javafx.geometry.Insets;
import javafx.scene.Group;
import javafx.scene.Scene;
import javafx.scene.control.Button;
import javafx.scene.control.ChoiceBox;
import javafx.scene.control.Label;
import javafx.scene.control.TextArea;
import javafx.scene.image.Image;
import javafx.scene.image.ImageView;
import javafx.scene.input.Clipboard;
import javafx.scene.input.ClipboardContent;
import javafx.scene.layout.BorderPane;
import javafx.scene.layout.HBox;
import javafx.scene.layout.Pane;
import javafx.scene.layout.Priority;
import javafx.scene.layout.VBox;
import javafx.scene.paint.Color;
import javafx.scene.shape.Circle;
import javafx.scene.shape.Polyline;
import javafx.scene.transform.Scale;
import javafx.stage.Stage;

public class Main extends Application {

    private static final double SIZE = 650; // px, same as FieldCoordinates

    private final Polyline controlLines = new Polyline();
    private final Polyline curveLine = new Polyline();
    private final TextArea code = new TextArea();
    private final ChoiceBox<String> facing = new ChoiceBox<>();
    Vector2d p0 = new Vector2d(500, 500);
    Vector2d p1 = new Vector2d(500, 3000);
    Vector2d p2 = new Vector2d(3000, 3000);
    Vector2d p3 = new Vector2d(3000, 500);
    @Override
    public void start(Stage stage) {
        ImageView fieldImage = new ImageView(new Image(getClass().getResourceAsStream("/field.png")));
        fieldImage.setFitWidth(SIZE);
        fieldImage.setFitHeight(SIZE);
        controlLines.setStroke(Color.LIGHTGRAY);
        curveLine.setStroke(Color.YELLOW);
        curveLine.setStrokeWidth(3);

        Circle h0 = createHandle(p0, Color.LIMEGREEN, 1);
        Circle h1 = createHandle(p1, Color.DODGERBLUE, 2);
        Circle h2 = createHandle(p2, Color.DODGERBLUE, 3);
        Circle h3 = createHandle(p3, Color.RED, 4);

        Group field = new Group(fieldImage, controlLines, curveLine, h0, h1, h2, h3);
        Pane fieldPane = new Pane(field);
        fieldPane.setPrefSize(SIZE, SIZE);
        fieldPane.setMinSize(0, 0);

        // grow and shrink the field with the window
        Scale scale = new Scale();
        field.getTransforms().add(scale);
        Runnable fit = () -> {
            double s = Math.min(fieldPane.getWidth(), fieldPane.getHeight()) / SIZE;
            scale.setX(s);
            scale.setY(s);
            field.setLayoutX((fieldPane.getWidth() - SIZE * s) / 2);
        };
        fieldPane.widthProperty().addListener(o -> fit.run());
        fieldPane.heightProperty().addListener(o -> fit.run());

        BorderPane root = new BorderPane(fieldPane);
        root.setBottom(createCodeBar());
        drawCurve();

        stage.setScene(new Scene(root));
        stage.setTitle("Odyssey Path Editor");
        stage.show();
    }

    private HBox createCodeBar() {
        code.setEditable(false);
        code.setPrefRowCount(5);
        code.setStyle("-fx-font-family: monospace; -fx-font-size: 11px;");
        HBox.setHgrow(code, Priority.ALWAYS);

        facing.getItems().addAll("right", "up", "left", "down"); // 90 degrees apart, counterclockwise
        facing.getSelectionModel().select(0);
        facing.setOnAction(e -> drawCurve());

        Button copy = new Button("Copy code");
        copy.setOnAction(e -> {
            ClipboardContent content = new ClipboardContent();
            content.putString(code.getText());
            Clipboard.getSystemClipboard().setContent(content);
        });

        HBox bar = new HBox(10, code, new VBox(6, new Label("Robot starts facing"), facing, copy));
        bar.setPadding(new Insets(10));
        return bar;
    }

    private Circle createHandle(Vector2d vector, Color color, int index) {
        Circle circle = new Circle(fieldX_MM_TO_PX(vector.getX()), fieldY_MM_TO_PX(vector.getY()), 8, color);

        final double[] dragDelta = new double[2];

        circle.setOnMousePressed(e -> {
            dragDelta[0] = circle.getCenterX() - e.getX();
            dragDelta[1] = circle.getCenterY() - e.getY();
        });

        circle.setOnMouseDragged(e -> {
            circle.setCenterX(clampToField(e.getX() + dragDelta[0]));
            circle.setCenterY(clampToField(e.getY() + dragDelta[1]));

            Vector2d updatedVector = new Vector2d(
                    fieldX_PX_TO_MM(circle.getCenterX()),
                    fieldY_PX_TO_MM(circle.getCenterY())
            );
            switch (index) {
                case 1:
                    p0 = updatedVector;
                    break;
                case 2:
                    p1 = updatedVector;
                    break;
                case 3:
                    p2 = updatedVector;
                    break;
                case 4:
                    p3 = updatedVector;
                    break;
            }

            drawCurve();
        });

        return circle;
    }

    private static double clampToField(double px) {
        return Math.max(0, Math.min(SIZE, px));
    }

    private void drawCurve() {
        controlLines.getPoints().clear();
        for (Vector2d p : new Vector2d[] {p0, p1, p2, p3}) addPoint(controlLines, p);

        BezierCurve curve = new BezierCurve(p0, p1, p2, p3, new ConstantInterpolator(0));
        curveLine.getPoints().clear();
        for (int i = 0; i <= 200; i++) addPoint(curveLine, curve.getPoint(i / 200.0));

        code.setText(PathCode.of(p0, p1, p2, p3, facing.getSelectionModel().getSelectedIndex() * Math.PI / 2));
    }

    private static void addPoint(Polyline line, Vector2d p) {
        line.getPoints().addAll(fieldX_MM_TO_PX(p.getX()), fieldY_MM_TO_PX(p.getY()));
    }

    public static void main(String[] args) {
        launch(args);
    }
}
